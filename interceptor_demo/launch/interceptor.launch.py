"""Launch interceptor_demo: два борта x500 + PN-перехват + цель (S-манёвры).

Проверенная механика (по PX4 v1.15.4 и проекту ROS2_Nav2_PX4_Gazebo):
  1. Gazebo Harmonic (server) стартует СНАРУЖИ c миром interceptor.world
     (`gz sim -r -s`); GUI опционально (headless:=false).
  2. Оба PX4 SITL запускаются напрямую (bin/px4, cwd=build/px4_sitl_default):
     - борт 0: PX4_SIM_MODEL=gz_x500_depth -> gz_bridge спавнит x500_depth_0
       (OakD-Lite, gz-топики /camera /camera_info, оба нескопированные);
     - борт 1: PX4_SIM_MODEL=gz_x500 -> x500_1 (красный корпус + шелл
       крыла 4.2 м, цель).
     PX4_GZ_STANDALONE=1 — rcS не пытается поднимать Gazebo сам.
     PX4_GZ_MODEL_POSE — поза спавна в координатах Gazebo (ENU):
      gz yaw 90° = NED курс 0 (север). Спавн-yaw обоих бортов — 90°: при
      yaw 180° EKF цели не проходит preflight ("Yaw estimate error"),
      курсы полёта задают ноды в setpoints.
     PX4_UXRCE_DDS_NS=px4_0 / px4_1 -> топики /px4_0/fmu/... и /px4_1/fmu/...
     (rcS: для инстанса != 0 добавляет `-n px4_<i>` uXRCE-клиенту).
  3. MicroXRCEAgent udp4 -p 8888 — один на оба борта.
  4. ros_gz_bridge с конфигом uav_sensors (gazebo_bridge.yaml):
     /camera -> /camera/image_raw и /clock; отдельные бриджи GT-поз бортов
     (/model/<name>/pose -> TFMessage), мирового клока и контактов мира
     (/world/interceptor/contact -> ros_gz_interfaces/Contacts).
  5. Ноды interceptor_demo: detector + radar_stub + seek + target_mission +
     trail (хвосты траекторий) + lock_frame (рамка захвата в Gazebo).
  6. Борт 1 (цель) стартует на 5 с позже борта 0 — иначе два PX4-логгера
     пишут .ulg в одно имя (%H_%M_%S.ulg) и один лог затирает другой.

Запуск (в контейнере uav_mission):
    ros2 launch interceptor_demo interceptor.launch.py            # headless
    ros2 launch interceptor_demo interceptor.launch.py gui:=true  # окно Gazebo
"""
from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PX4_ROOT = '/workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot'
PX4_BUILD = os.path.join(PX4_ROOT, 'build/px4_sitl_default')
PX4_BIN = os.path.join(PX4_BUILD, 'bin/px4')
PX4_MODELS = os.path.join(PX4_ROOT, 'Tools/simulation/gz/models')

# Позы спавна в координатах Gazebo (ENU, gz yaw).
# Перехватчик: gz yaw 90° -> NED курс 0 (север) — цель видна в кадре сразу.
POSE_INTERCEPTOR = '0,0,0.1,0,0,1.5708'
# Цель: N 60 м, E 40 м (NED). Ориентация спавна 90° (север) — та же, что у
# перехватчика: при yaw спавна 180° EKF цели не проходит preflight
# ("Yaw estimate error"); курс полёта (270°, запад) задаёт target-нода
# в setpoints, спавн-ориентация на траекторию не влияет.
POSE_TARGET = '40,60,0.1,0,0,1.5708'


def _px4_env(instance: int, model: str, ns: str, pose: str) -> dict:
    env = dict(os.environ)
    env['PX4_SIM_MODEL'] = model
    env['PX4_GZ_STANDALONE'] = '1'
    env['PX4_GZ_WORLD'] = 'interceptor'
    env['PX4_GZ_MODEL_POSE'] = pose
    env['PX4_UXRCE_DDS_NS'] = ns
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
        [PX4_MODELS, env.get('GZ_SIM_RESOURCE_PATH', '')])
    env['px4_instance'] = str(instance)
    return env



def generate_launch_description() -> LaunchDescription:
    pkg = get_package_share_directory('interceptor_demo')
    uav_sensors = get_package_share_directory('uav_sensors')
    cfg = os.path.join(pkg, 'config', 'interceptor.yaml')
    world = os.path.join(pkg, 'worlds', 'interceptor.world')
    bridge_yaml = os.path.join(uav_sensors, 'config', 'gazebo_bridge.yaml')

    gui = LaunchConfiguration('gui')

    # GZ_SIM_RESOURCE_PATH нужен И серверу (он резолвит <uri>model://x500</uri>
    # при спавне от gz_bridge), и px4-процессам.
    gz_env = dict(os.environ)
    gz_env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
        [PX4_MODELS, pkg, gz_env.get('GZ_SIM_RESOURCE_PATH', '')])

    # --- 1. Gazebo Harmonic: сервер с нашим миром ---
    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '-v1', world], output='screen',
        env=gz_env)
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v1'], output='screen',
        condition=IfCondition(gui))

    # --- 2. PX4 SITL x2 ---
    px4_0 = ExecuteProcess(
        cmd=[PX4_BIN, '-i', '0'], cwd=PX4_BUILD, output='screen',
        env=_px4_env(0, 'gz_x500_depth', 'px4_0', POSE_INTERCEPTOR))
    # Борт 1 стартует на 5 с позже: логгер PX4 называет файл полёта
    # %H_%M_%S.ulg (logger.cpp) в общем rootfs/log — два инстанса, стартовавшие
    # в одну секунду, затёрли бы .ulg друг друга. Разный старт -> два файла
    # (в QGC 5.1.4 Log Viewer → Map по ним рисуются ОБА трека).
    px4_1 = ExecuteProcess(
        cmd=[PX4_BIN, '-i', '1'], cwd=PX4_BUILD, output='screen',
        env=_px4_env(1, 'gz_x500', 'px4_1', POSE_TARGET))

    # --- 3. MicroXRCEAgent ---
    agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], output='screen')

    # --- 4. Мост сенсоров Gazebo -> ROS2 ---
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_yaml}'],
        output='screen')

    # --- 4b. Мост GT-поз бортов (радар-дистанция + высотный контур цели).
    # PosePublisher, встроенный в SDF моделей (scripts/patch_px4_models.sh),
    # в gz-sim 8.11 публикует /model/<name>/pose; use_pose_vector_msg=true
    # делает её Pose_V, ros_gz_bridge мапит в TFMessage с child_frame_id=name.
    pose_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=[
            '/model/x500_depth_0/pose@tf2_msgs/msg/TFMessage'
            '[gz.msgs.Pose_V',
            '/model/x500_1/pose@tf2_msgs/msg/TFMessage'
            '[gz.msgs.Pose_V',
        ],
        output='screen')


    # --- 4c. Мост мирового времени: headless-сервер gz (без GUI) публикует
    # только /world/<name>/clock — глобальный /clock даёт лишь GUI-процесс.
    # Ноды на use_sim_time без /clock стоят (таймеры не тикают), поэтому
    # мостим мировой клок в /clock — сим-время работает и без GUI.
    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=[
            '/world/interceptor/clock@rosgraph_msgs/msg/Clock'
            '[gz.msgs.Clock',
        ],
        output='screen')

    # --- 4d. Мост контактов мира (gz.msgs.Contacts -> ros_gz_interfaces):
    # физический таран «перехватчик — цель» = событие HIT в seek_node.
    contact_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=[
            '/world/interceptor/contact@ros_gz_interfaces/msg/Contacts'
            '[gz.msgs.Contacts',
        ],
        output='screen')

    # --- 5. Ноды перехвата (после подъёма PX4) ---
    detector = Node(
        package='interceptor_demo', executable='interceptor_detector',
        parameters=[cfg], output='screen')
    radar = Node(
        package='interceptor_demo', executable='interceptor_radar_stub',
        parameters=[cfg], output='screen')
    seek = Node(
        package='interceptor_demo', executable='interceptor_seek',
        parameters=[cfg], output='screen')
    target = Node(
        package='interceptor_demo', executable='interceptor_target_mission',
        parameters=[cfg], output='screen')
    # Хвосты траекторий: перехватчик — оранжевый, цель — красный
    # (сегменты через gz service, см. trail_node.py).
    trail = Node(
        package='interceptor_demo', executable='interceptor_trail',
        parameters=[cfg], output='screen')
    # Рамка захвата в Gazebo: голубая рамка 3 м вокруг цели (билборд к
    # камере), активна при свежих детекциях/радарных углах.
    lock_frame = Node(
        package='interceptor_demo', executable='interceptor_lock_frame',
        parameters=[cfg], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='true = показать GUI Gazebo (на llvmpipe медленно)'),
        gz_server,
        gz_gui,
        TimerAction(period=3.0, actions=[px4_0, agent, bridge,
                                         pose_bridge, clock_bridge,
                                         contact_bridge]),
        # Цель (борт 1) — на 5 с позже: два РАЗНЫХ .ulg-лога за прогон.
        TimerAction(period=8.0, actions=[px4_1]),
        TimerAction(period=5.0, actions=[detector, radar, seek, target,
                                         trail, lock_frame]),
    ])
