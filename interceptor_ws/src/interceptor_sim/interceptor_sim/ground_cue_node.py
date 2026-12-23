"""Наземное целеуказание (симулятор): азимут и угол места цели, 1 Гц.

Публикует /ground/cue (Float32MultiArray [bearing_rad, elev_rad, valid]),
bearing — NED-азимут от перехватчика на цель (atan2(E, N)), elev > 0 — цель
выше. Используется в RE_ATTACK (разворот на цель) и SEARCH.
TODO-HW: реальный наземный радар/акустика.
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class GroundCueNode(Node):
    def __init__(self) -> None:
        super().__init__('ground_cue_node')
        self.declare_parameter('cue_topic', '/ground/cue')
        self.declare_parameter('rate_hz', 1.0)
        self.declare_parameter('sigma_deg', 2.0)
        self.declare_parameter('outage_prob', 0.0)
        self.declare_parameter('seed', 7)
        p = self.get_parameter
        self.sigma = math.radians(float(p('sigma_deg').value))
        self.outage = float(p('outage_prob').value)
        self.rng = np.random.default_rng(int(p('seed').value))
        self.pub = self.create_publisher(
            Float32MultiArray, str(p('cue_topic').value), 10)
        self.create_subscription(Float32MultiArray, '/sim/own_state',
                                 self._on_own, 10)
        self.create_subscription(Float32MultiArray, '/sim/target_state',
                                 self._on_target, 10)
        self.own = None
        self.tgt = None
        self.create_timer(1.0 / float(p('rate_hz').value), self._tick)

    def _on_own(self, msg: Float32MultiArray) -> None:
        self.own = list(msg.data)

    def _on_target(self, msg: Float32MultiArray) -> None:
        self.tgt = list(msg.data)

    def _tick(self) -> None:
        if self.own is None or self.tgt is None:
            return
        r_vec = np.array(self.tgt[0:3], float) - np.array(self.own[0:3], float)
        horiz = float(np.hypot(r_vec[0], r_vec[1]))
        bearing = float(np.arctan2(r_vec[1], r_vec[0]))
        elev = float(np.arctan2(-r_vec[2], max(horiz, 1e-6)))
        valid = not (self.outage > 0.0 and self.rng.random() < self.outage)
        if valid:
            bearing += float(self.rng.normal(0.0, self.sigma))
            elev += float(self.rng.normal(0.0, self.sigma))
        self.pub.publish(Float32MultiArray(
            data=[bearing, elev, 1.0 if valid else 0.0]))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GroundCueNode()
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
