"""Своя телеметрия перехватчика в NED -> /sim/own_state (20 Гц).

Источник (параметр own_source):
  * 'mavros'   — /mavros/local_position/pose + /velocity_local (ENU);
  * 'px4_dds'  — px4_msgs VehicleLocalPosition (уже NED, fmu_prefix).

Публикует Float32MultiArray [x, y, z, vx, vy, vz] в NED (метры, м/с).
Симуляторные сенсоры (радар, сикер, целеуказание) используют этот поток как
«свою» геометрию, чтобы не зависеть от выбора бэкенда управления.
"""
from __future__ import annotations

from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from .frames import enu_to_ned, enu_vel_to_ned


class OwnStatePublisher:
    """Читает свою позу/скорость и публикует NED-поток /sim/own_state."""

    def __init__(self, node: Node, source: str = 'mavros',
                 fmu_prefix: str = '', topic: str = '/sim/own_state',
                 rate_hz: float = 20.0) -> None:
        self.node = node
        self.p = None            # (N, E, D)
        self.v = (0.0, 0.0, 0.0)
        self._pub = node.create_publisher(Float32MultiArray, topic, 10)
        if source == 'px4_dds':
            self._init_px4(fmu_prefix)
        else:
            self._init_mavros()
        node.create_timer(1.0 / rate_hz, self._tick)

    def _init_mavros(self) -> None:
        n = self.node
        n.create_subscription(PoseStamped, '/mavros/local_position/pose',
                              self._on_pose, 10)
        n.create_subscription(TwistStamped, '/mavros/local_position/velocity_local',
                              self._on_vel, 10)

    def _init_px4(self, prefix: str) -> None:
        from px4_msgs.msg import VehicleLocalPosition
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                               ReliabilityPolicy)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
        self.node.create_subscription(
            VehicleLocalPosition, f'{prefix}/fmu/out/vehicle_local_position',
            self._on_px4_pos, qos)

    def _on_pose(self, msg: PoseStamped) -> None:
        t = msg.pose.position
        self.p = enu_to_ned((t.x, t.y, t.z))

    def _on_vel(self, msg: TwistStamped) -> None:
        t = msg.twist.linear
        self.v = enu_vel_to_ned((t.x, t.y, t.z))

    def _on_px4_pos(self, msg) -> None:
        self.p = (float(msg.x), float(msg.y), float(msg.z))
        self.v = (float(msg.vx), float(msg.vy), float(msg.vz))

    def _tick(self) -> None:
        if self.p is None:
            return
        m = Float32MultiArray()
        m.data = [float(self.p[0]), float(self.p[1]), float(self.p[2]),
                  float(self.v[0]), float(self.v[1]), float(self.v[2])]
        self._pub.publish(m)
