"""Радар (симулятор): дальность и range-rate по GT-позам + шум σ=0.5 м.

Подписки: /sim/own_state, /sim/target_state (NED).
Публикации: /interceptor/radar_range (Float32, м),
            /interceptor/radar_range_rate (Float32, м/с, >0 — дальность растёт).
TODO-HW: заменить на mmWave 60 ГГц (дальность + range-rate).
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray


class RadarNode(Node):
    def __init__(self) -> None:
        super().__init__('radar_node')
        self.declare_parameter('range_topic', '/interceptor/radar_range')
        self.declare_parameter('range_rate_topic',
                               '/interceptor/radar_range_rate')
        self.declare_parameter('sigma_range', 0.5)
        self.declare_parameter('sigma_rate', 0.5)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('seed', 12345)
        p = self.get_parameter
        self.sigma_r = float(p('sigma_range').value)
        self.sigma_rr = float(p('sigma_rate').value)
        self.rng = np.random.default_rng(int(p('seed').value))
        self.pub_r = self.create_publisher(
            Float32, str(p('range_topic').value), 10)
        self.pub_rr = self.create_publisher(
            Float32, str(p('range_rate_topic').value), 10)
        self.create_subscription(Float32MultiArray, '/sim/own_state',
                                 self._on_own, 10)
        self.create_subscription(Float32MultiArray, '/sim/target_state',
                                 self._on_target, 10)
        self.own = None
        self.tgt = None
        self.last = None
        self.create_timer(1.0 / float(p('rate_hz').value), self._tick)

    def _on_own(self, msg: Float32MultiArray) -> None:
        self.own = list(msg.data)

    def _on_target(self, msg: Float32MultiArray) -> None:
        self.tgt = list(msg.data)

    def _tick(self) -> None:
        if self.own is None or self.tgt is None:
            return
        r_vec = np.array(self.tgt[0:3], float) - np.array(self.own[0:3], float)
        r = float(np.linalg.norm(r_vec))
        if r > 1e-6:
            u = r_vec / r
            v_rel = np.array(self.tgt[3:6], float) - np.array(self.own[3:6],
                                                              float)
            rr = float(np.dot(u, v_rel))
        else:
            rr = 0.0
        r_meas = max(0.0, r + float(self.rng.normal(0.0, self.sigma_r)))
        rr_meas = rr + float(self.rng.normal(0.0, self.sigma_rr))
        self.pub_r.publish(Float32(data=float(r_meas)))
        self.pub_rr.publish(Float32(data=float(rr_meas)))
        self.last = (r_meas, rr_meas)
        if not hasattr(self, '_logged'):
            self._logged = True
            self.get_logger().info('Радар: дальность и range-rate (σ=0.5 м)')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RadarNode()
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
