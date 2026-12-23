"""Кинематическая цель: 50 м/с, высота 60 м, S-манёвры 150 м / 20 с на
последних 2 км маршрута (ТЗ). Движение — в Gazebo через SetEntityPose
(ros_gz_interfaces/srv/SetEntityPose, Gazebo Harmonic; в Classic был
set_entity_state — API другой).

Публикует GT цели в NED: /sim/target_state (Float32MultiArray
[x, y, z, vx, vy, vz]) — им пользуются radar_node, seeker_stub, ground_cue.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from interceptor_core.episode import TargetConfig, TargetKinematics

from .frames import ned_to_enu

try:                                   # ros_gz_interfaces может отсутствовать
    from ros_gz_interfaces.srv import SetEntityPose
except Exception:                      # pragma: no cover
    SetEntityPose = None


def _yaw_quat(yaw: float):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


class TargetMover(Node):
    def __init__(self) -> None:
        super().__init__('target_mover')
        self.declare_parameter('world', 'interceptor')
        self.declare_parameter('entity_name', 'x500_1')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('start_n', 0.0)
        self.declare_parameter('start_e', 0.0)
        self.declare_parameter('heading_deg', 0.0)
        self.declare_parameter('speed', 50.0)
        self.declare_parameter('altitude', 60.0)
        self.declare_parameter('s_maneuver', True)
        self.declare_parameter('s_amp', 150.0)
        self.declare_parameter('s_period', 20.0)
        self.declare_parameter('s_window', 2000.0)
        self.declare_parameter('route_length', 4000.0)
        self.declare_parameter('a_lat_max', 20.0)
        self.declare_parameter('state_topic', '/sim/target_state')
        self.declare_parameter('service_wait_s', 10.0)
        p = self.get_parameter

        cfg = TargetConfig(
            speed=float(p('speed').value),
            altitude=float(p('altitude').value),
            s_maneuver=bool(p('s_maneuver').value),
            s_amp=float(p('s_amp').value),
            s_period=float(p('s_period').value),
            s_window=float(p('s_window').value),
            route_length=float(p('route_length').value),
            a_lat_max=float(p('a_lat_max').value))
        self.kin = TargetKinematics(cfg)
        self.kin.p[0] += float(p('start_n').value)
        self.kin.p[1] += float(p('start_e').value)
        self.kin.heading = math.radians(float(p('heading_deg').value))
        self.dt = 1.0 / float(p('rate_hz').value)
        self.pub = self.create_publisher(
            Float32MultiArray, str(p('state_topic').value), 10)
        self.srv_name = f'/world/{p("world").value}/set_pose'
        self.entity = str(p('entity_name').value)
        self.cli = None
        self._pending = False
        self._wait_t = 0.0
        if SetEntityPose is not None:
            self.cli = self.create_client(SetEntityPose, self.srv_name)
        else:
            self.get_logger().warning(
                'ros_gz_interfaces не найден: цель двигается только в /sim')
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'Цель: {self.entity} v={cfg.speed} м/с h={cfg.altitude} м '
            f'S-манёвр={cfg.s_maneuver} ({cfg.s_amp} м / {cfg.s_period} с), '
            f'сервис {self.srv_name}')

    def _tick(self) -> None:
        self.kin.step(self.dt)
        p, v = self.kin.p, self.kin.v
        m = Float32MultiArray()
        m.data = [float(p[0]), float(p[1]), float(p[2]),
                  float(v[0]), float(v[1]), float(v[2])]
        self.pub.publish(m)
        self._push_pose()

    def _push_pose(self) -> None:
        if self.cli is None or self._pending:
            return
        if not self.cli.service_is_ready():
            self._wait_t += self.dt
            if self._wait_t > 5.0:
                self._wait_t = 0.0
                self.get_logger().warning(
                    f'Сервис {self.srv_name} не готов (gz sim запущен?)')
            return
        p = self.kin.p
        x, y, z = ned_to_enu((p[0], p[1], p[2]))
        req = SetEntityPose.Request()
        req.entity.name = self.entity
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        q = _yaw_quat(-self.kin.heading)      # NED yaw -> ENU yaw = -yaw
        pose.orientation.x, pose.orientation.y = q[0], q[1]
        pose.orientation.z, pose.orientation.w = q[2], q[3]
        req.pose = pose
        self._pending = True
        fut = self.cli.call_async(req)
        fut.add_done_callback(self._done)

    def _done(self, fut) -> None:
        self._pending = False
        try:
            res = fut.result()
            if res is not None and hasattr(res, 'success') and not res.success:
                self.get_logger().warning('SetEntityPose: success=false')
        except Exception as exc:          # pragma: no cover
            self.get_logger().warning(f'SetEntityPose ошибка: {exc}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TargetMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
