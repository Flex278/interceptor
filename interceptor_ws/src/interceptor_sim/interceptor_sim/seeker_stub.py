"""Сикер-заглушка: bbox цели в кадре -> /seeker/detections + /seeker/boresight.

seeker_mode:
  * 'synth' (по умолчанию) — синтетические боксы из GT-геометрии через
    pinhole-модель (interceptor_core.sensors.SyntheticSeeker): шум, пропуски,
    латентность, отключение камеры по дальности cam_off_range;
  * 'hsv' — реальные кадры /camera/image_raw + HSV-детектор (перенос из
    interceptor_demo/detector_node.py; требует cv_bridge и камеру Gazebo).

Боресcайт сикера — гиростабилизированная платформа (TrackingGimbal): следит
за ЛВ и публикуется в NED как /seeker/boresight (Float32MultiArray [x,y,z]) —
по нему guidance_node строит кадр камеры.
TODO-HW: заменить synth на RKNN-детектор на RK3588.
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from interceptor_core.episode import TrackingGimbal
from interceptor_core.sensors import Detection, SyntheticSeeker


class SeekerStub(Node):
    def __init__(self) -> None:
        super().__init__('seeker_stub')
        self.declare_parameter('seeker_mode', 'synth')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('fx', 1600.0)
        self.declare_parameter('fy', 1600.0)
        self.declare_parameter('img_w', 1280)
        self.declare_parameter('img_h', 720)
        self.declare_parameter('target_span', 3.5)
        self.declare_parameter('sigma_px', 1.0)
        self.declare_parameter('dropout', 0.15)
        self.declare_parameter('latency', 0.06)
        self.declare_parameter('cam_off_range', -1.0)   # <0 — камера всегда вкл
        self.declare_parameter('gimbal_tau', 0.05)
        self.declare_parameter('detections_topic', '/seeker/detections')
        self.declare_parameter('boresight_topic', '/seeker/boresight')
        self.declare_parameter('seed', 1)
        self.declare_parameter('h_lo', 0.96)
        self.declare_parameter('h_hi', 0.06)
        self.declare_parameter('s_min', 0.35)
        self.declare_parameter('v_min', 0.25)
        self.declare_parameter('min_area', 12)
        p = self.get_parameter
        self.mode = str(p('seeker_mode').value)
        self.dt = 1.0 / float(p('rate_hz').value)
        cam_off = float(p('cam_off_range').value)
        self.seeker = SyntheticSeeker(
            fx=float(p('fx').value), fy=float(p('fy').value),
            img_w=int(p('img_w').value), img_h=int(p('img_h').value),
            target_span=float(p('target_span').value),
            rate_hz=float(p('rate_hz').value),
            sigma_px=float(p('sigma_px').value),
            dropout=float(p('dropout').value),
            latency=float(p('latency').value),
            cam_off_range=None if cam_off < 0 else cam_off,
            seed=int(p('seed').value))
        self.gimbal = TrackingGimbal(tau=float(p('gimbal_tau').value))
        self.pub_det = self.create_publisher(
            Float32MultiArray, str(p('detections_topic').value), 10)
        self.pub_bore = self.create_publisher(
            Float32MultiArray, str(p('boresight_topic').value), 10)
        self.create_subscription(Float32MultiArray, '/sim/own_state',
                                 self._on_own, 10)
        self.create_subscription(Float32MultiArray, '/sim/target_state',
                                 self._on_target, 10)
        self.own = None
        self.tgt = None
        self.last_bbox = None
        if self.mode == 'hsv':
            self._init_hsv()
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(f'Сикер: mode={self.mode}, '
                               f'fx={self.seeker.fx}, {self.seeker.img_w}x'
                               f'{self.seeker.img_h}')

    # ---- HSV-режим (перенос из interceptor_demo/detector_node.py) ----
    def _init_hsv(self) -> None:
        try:
            from cv_bridge import CvBridge
            from sensor_msgs.msg import Image
        except Exception as exc:          # pragma: no cover
            self.get_logger().error(f'hsv: нет cv_bridge/Image: {exc}')
            self.mode = 'synth'
            return
        p = self.get_parameter
        self.h_lo = float(p('h_lo').value)
        self.h_hi = float(p('h_hi').value)
        self.s_min = float(p('s_min').value)
        self.v_min = float(p('v_min').value)
        self.min_area = int(p('min_area').value)
        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image_raw',
                                 self._on_image, 10)

    def _on_image(self, msg) -> None:
        import cv2
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        smin, vmin = int(self.s_min * 255), int(self.v_min * 255)
        if self.h_lo > self.h_hi:            # красный через границу 1.0
            mask = cv2.inRange(hsv, (int(self.h_lo * 179), smin, vmin),
                               (179, 255, 255))
            mask |= cv2.inRange(hsv, (0, smin, vmin),
                                (int(self.h_hi * 179), 255, 255))
        else:
            mask = cv2.inRange(hsv, (int(self.h_lo * 179), smin, vmin),
                               (int(self.h_hi * 179), 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for c in contours:
            if cv2.contourArea(c) < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            if best is None or w * h > best[2] * best[3]:
                best = (float(x), float(y), float(w), float(h))
        if best is None:
            self.last_bbox = None
            return
        x, y, w, h = best
        self.last_bbox = Detection(
            t=self.get_clock().now().nanoseconds * 1e-9,
            u=x + 0.5 * w, v=y + 0.5 * h, w=w, h=h, conf=1.0)

    def _on_own(self, msg: Float32MultiArray) -> None:
        self.own = list(msg.data)

    def _on_target(self, msg: Float32MultiArray) -> None:
        self.tgt = list(msg.data)

    def _tick(self) -> None:
        if self.own is None or self.tgt is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        p_i = np.array(self.own[0:3], float)
        p_t = np.array(self.tgt[0:3], float)
        los = p_t - p_i
        rng = float(np.linalg.norm(los))
        if rng < 1e-6:
            return
        self.gimbal.point(los / rng, self.dt)
        self.pub_bore.publish(Float32MultiArray(
            data=[float(self.gimbal.u[0]), float(self.gimbal.u[1]),
                  float(self.gimbal.u[2])]))
        if self.mode == 'hsv':
            det = self.last_bbox
            self.last_bbox = None
        else:
            det = self.seeker.observe(t, p_i, self.gimbal.u, 0.0, p_t)
        if det is None:
            return
        m = Float32MultiArray()
        m.data = [float(det.u), float(det.v), float(det.w), float(det.h),
                  float(det.conf), float(det.t)]
        self.pub_det.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SeekerStub()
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

