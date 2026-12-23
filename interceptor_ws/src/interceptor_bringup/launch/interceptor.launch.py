"""Launch interceptor_ws: SITL (Gazebo Harmonic + PX4) + симуляторные сенсоры
+ guidance_node. Цель — кинематическая (SetEntityPose, 50 м/с, 60 м).

Аргументы:
    gui:=false            GUI Gazebo (на llvmpipe медленно)
    sitl:=true            поднимать ли gz sim + PX4 (false — только ноды)
    backend:=mavros       'mavros' (default) | 'px4_dds'
    seeker_mode:=synth    'synth' (pinhole) | 'hsv' (реальная камера)
    cam_off_range:=-1     отключение камеры при дальности < X м (-1 — выкл)
    target_s_maneuver:=true

Запуск (в контейнере, см. Dockerfile/scripts/build.sh):
    ros2 launch interceptor_bringup interceptor.launch.py
    ros2 launch interceptor_bringup interceptor.launch.py backend:=px4_dds
"""
from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PX4_ROOT = os.environ.get('PX4_ROOT',
                          '/workspaces/ROS2_Nav2_PX4_Gazebo/PX4-Autopilot')
PX4_BUILD = os.path.join(PX4_ROOT, 'build/px4_sitl_default')
PX4_BIN = os.path.join(PX4_BUILD, 'bin/px4')
PX4_MODELS = os.path.join(PX4_ROOT, 'Tools/simulation/gz/models')

# ENU Gazebo: перехватчик (0,0), цель — на N 1500 м (ENU y=1500), z=60 м
POSE_INTERCEPTOR = '0,0,0.1,0,0,1.5708'
POSE_TARGET = '0,1500,0.1,0,0,-1.5708'


def _px4_env(instance: int, model: str, ns: str, pose: str,
             world: str) -> dict:
    env = dict(os.environ)
    env['PX4_SIM_MODEL'] = model
    env['PX4_GZ_STANDALONE'] = '1'
    env['PX4_GZ_WORLD'] = world
    env['PX4_GZ_MODEL_POSE'] = pose
    env['PX4_UXRCE_DDS_NS'] = ns
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
        [PX4_MODELS, env.get('GZ_SIM_RESOURCE_PATH', '')])
    env['px4_instance'] = str(instance)
    return env


def generate_launch_description() -> LaunchDescription:
    bringup = get_package_share_directory('interceptor_bringup')
    cfg = os.path.join(bringup, 'config', 'interceptor.yaml')
    world_file = os.path.join(bringup, 'worlds', 'interceptor.world')
    models_dir = os.path.join(bringup, 'models')

    gui = LaunchConfiguration('gui')
    sitl = LaunchConfiguration('sitl')
    backend = LaunchConfiguration('backend')
    seeker_mode = LaunchConfiguration('seeker_mode')
    cam_off = LaunchConfiguration('cam_off_range')
    s_man = LaunchConfiguration('target_s_maneuver')

    gz_env = dict(os.environ)
    gz_env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
        [PX4_MODELS, models_dir, bringup, gz_env.get('GZ_SIM_RESOURCE_PATH', '')])

    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '-v1', world_file], output='screen',
        env=gz_env, condition=IfCondition(sitl))
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v1'], output='screen',
        condition=IfCondition(gui))
    # Перехватчик: PX4 SITL (x500). Цель — кинематическая модель без PX4.
    px4_0 = ExecuteProcess(
        cmd=[PX4_BIN, '-i', '0'], cwd=PX4_BUILD, output='screen',
        env=_px4_env(0, 'gz_x500', 'px4_0', POSE_INTERCEPTOR, 'interceptor'),
        condition=IfCondition(sitl))
    # XRCE-агент нужен только бэкенду px4_dds
    agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], output='screen',
        condition=IfCondition(PythonExpression(
            ["'", backend, "' == 'px4_dds'"])))
    # Спавн цели (модель из interceptor_bringup/models/target_glider)
    spawn_target = ExecuteProcess(
        cmd=['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'interceptor',
             '-name', 'target_glider', '-x', '0', '-y', '1500', '-z', '60',
             '-file', os.path.join(models_dir, 'target_glider', 'model.sdf')],
        output='screen', condition=IfCondition(sitl))

    # MAVROS: PX4 instance 0 -> UDP 14540 (offboard), GCS 14550
    mavros = Node(
        package='mavros', executable='mavros_node', output='screen',
        namespace='mavros',
        parameters=[cfg, {
            'fcu_url': 'udp://:14540@127.0.0.1:14557',
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
        }])

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['/world/interceptor/clock@rosgraph_msgs/msg/Clock'
                   '[gz.msgs.Clock'], output='screen')

    nodes = [
        Node(package='interceptor_sim', executable='target_mover',
             parameters=[cfg, {'s_maneuver': s_man}], output='screen'),
        Node(package='interceptor_sim', executable='radar_node',
             parameters=[cfg], output='screen'),
        Node(package='interceptor_sim', executable='seeker_stub',
             parameters=[cfg, {'seeker_mode': seeker_mode,
                               'cam_off_range': cam_off}], output='screen'),
        Node(package='interceptor_sim', executable='ground_cue_node',
             parameters=[cfg], output='screen'),
        Node(package='interceptor_guidance', executable='guidance_node',
             parameters=[cfg, {'backend': backend}], output='screen'),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('sitl', default_value='true'),
        DeclareLaunchArgument('backend', default_value='mavros'),
        DeclareLaunchArgument('seeker_mode', default_value='synth'),
        DeclareLaunchArgument('cam_off_range', default_value='-1.0'),
        DeclareLaunchArgument('target_s_maneuver', default_value='true'),
        gz_server, gz_gui,
        TimerAction(period=3.0, actions=[px4_0, agent, clock_bridge,
                                         mavros, spawn_target]),
        TimerAction(period=6.0, actions=nodes),
    ])
