"""HSV-детектор воздушной цели (День 2, этап 1).

Подписка:   /camera/image_raw (sensor_msgs/Image)
Публикация: /interceptor/detections (uav_msgs/TargetDetection)

Алгоритм (numpy, БЕЗ cv2 — cv2 в контейнере живёт в venv):
RGB -> HSV -> пороговая маска по цвету цели (по умолчанию ярко-оранжевая
окраска борта-цели) -> bbox по индексам маски -> фильтры площади/заливки.
Одиночная цель в чистом небе — связные компоненты не нужны.

Параметры HSV в config/interceptor.yaml; калибруются по факту окраски цели.
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from std_msgs.msg import String

from uav_msgs.msg import TargetDetection

from interceptor_demo.cv_utils import image_to_bgr


def rgb_to_hsv_np(rgb: np.ndarray) -> np.ndarray:
    """RGB (H, W, 3) uint8 -> HSV float32: H в [0, 1), S, V в [0, 1]."""
    rgbf = rgb.astype(np.float32) / 255.0
    r, g, b = rgbf[..., 0], rgbf[..., 1], rgbf[..., 2]
    maxc = np.max(rgbf, axis=-1)
    minc = np.min(rgbf, axis=-1)
    delta = maxc - minc
    v = maxc
    s = np.where(maxc > 0, delta / np.maximum(maxc, 1e-6), 0.0)
    denom = np.maximum(delta, 1e-6)
    rc = (maxc - r) / denom
    gc = (maxc - g) / denom
    bc = (maxc - b) / denom
    h = np.select([delta <= 0, maxc == r, maxc == g],
                  [0.0, bc - gc, 2.0 + rc - bc],
                  default=4.0 + gc - rc)
    h = (h / 6.0) % 1.0
    return np.stack([h, s, v], axis=-1).astype(np.float32)


def detect_target_hsv(bgr: np.ndarray, h_lo: float, h_hi: float, s_min: float,
                      v_min: float, min_area: int,
                      max_area_frac: float) -> tuple[tuple[int, int, int, int], int] | None:
    """Поиск цели по HSV-маске.

    Возвращает (bbox=(x_min, y_min, x_max, y_max), площадь маски) или None.
    """
    hsv = rgb_to_hsv_np(bgr[:, :, ::-1])
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    if h_lo <= h_hi:
        mask = (h >= h_lo) & (h <= h_hi)
    else:  # диапазон через границу 1.0/0.0 (красный)
        mask = (h >= h_lo) | (h <= h_hi)
    mask &= (s >= s_min) & (v >= v_min)
    ys, xs = np.nonzero(mask)
    if xs.size < min_area:
        return None
    x_min, x_max = int(xs.min()), int(xs.max())
    y_min, y_max = int(ys.min()), int(ys.max())
    if xs.size > max_area_frac * mask.size:
        return None
    fill = xs.size / float(max(1, (x_max - x_min + 1) * (y_max - y_min + 1)))
    if fill < 0.15:
        return None  # широкая разреженная полоса = мусор (земля, блики)
    return (x_min, y_min, x_max, y_max), int(xs.size)



class DetectorNode(Node):
    """Нода детекции цели в кадре камеры перехватчика."""

    def __init__(self) -> None:
        super().__init__('interceptor_detector')
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('detections_topic', '/interceptor/detections')
        self.declare_parameter('h_lo', 0.02)
        self.declare_parameter('h_hi', 0.11)
        self.declare_parameter('s_min', 0.45)
        self.declare_parameter('v_min', 0.35)
        self.declare_parameter('min_area', 25)
        self.declare_parameter('max_area_frac', 0.5)
        self.declare_parameter('class_name', 'target_drone')
        # Рамка захвата: размеченный кадр (ТЗ «показывает рамку захвата»).
        self.declare_parameter('annotated_topic', '/interceptor/annotated_image')
        self.declare_parameter('state_topic', '/interceptor/state')

        p = self.get_parameter
        self._p = {
            'h_lo': float(p('h_lo').value),
            'h_hi': float(p('h_hi').value),
            's_min': float(p('s_min').value),
            'v_min': float(p('v_min').value),
            'min_area': int(p('min_area').value),
            'max_area_frac': float(p('max_area_frac').value),
            'class_name': str(p('class_name').value),
        }
        self._pub = self.create_publisher(
            TargetDetection, p('detections_topic').value, 10)
        self._img_pub = self.create_publisher(
            Image, p('annotated_topic').value, 10)
        self.create_subscription(
            Image, p('camera_topic').value, self._on_image,
            qos_profile_sensor_data)
        self.create_subscription(
            String, p('state_topic').value, self._on_state, 10)
        self._bad_enc_warned = False
        self._locked = False
        self.get_logger().info(
            f'DetectorNode: cam={p("camera_topic").value}, '
            f'HSV H[{self._p["h_lo"]:.2f}..{self._p["h_hi"]:.2f}] '
            f'S>={self._p["s_min"]} V>={self._p["v_min"]}')

    def _on_state(self, msg: String) -> None:
        """Рамка жёлтая в фазах захвата/атаки, зелёная при поиске."""
        self._locked = msg.data in ('STRIKE', 'TERMINAL', 'FINAL')

    @staticmethod
    def _draw_rect(bgr: np.ndarray, x_min: int, y_min: int, x_max: int,
                   y_max: int, color: tuple[int, int, int],
                   thick: int = 3) -> None:
        """Прямоугольник на BGR-кадре (numpy, без cv2)."""
        h, w = bgr.shape[:2]
        x_min = max(0, min(x_min, w - 1))
        x_max = max(0, min(x_max, w - 1))
        y_min = max(0, min(y_min, h - 1))
        y_max = max(0, min(y_max, h - 1))
        bgr[y_min:y_min + thick, x_min:x_max + 1] = color
        bgr[max(0, y_max - thick + 1):y_max + 1, x_min:x_max + 1] = color
        bgr[y_min:y_max + 1, x_min:x_min + thick] = color
        bgr[y_min:y_max + 1, max(0, x_max - thick + 1):x_max + 1] = color

    def _publish_annotated(self, bgr: np.ndarray, x_min: int, y_min: int,
                           x_max: int, y_max: int) -> None:
        """Рамка захвата: зелёная — поиск цели, жёлтая — ЗАХВАТ/атака."""
        # image_to_bgr может вернуть read-only массив (np.frombuffer) —
        # рисование in-place требует собственной копии кадра.
        bgr = bgr.copy()
        color = (0, 255, 255) if self._locked else (0, 255, 0)
        self._draw_rect(bgr, x_min, y_min, x_max, y_max, color)
        # Маркер центра рамки.
        cx, cy = (x_min + x_max) // 2, (y_min + y_max) // 2
        bgr[max(0, cy - 4):cy + 5, max(0, cx - 1):cx + 2] = color
        out = Image()
        out.height, out.width = bgr.shape[0], bgr.shape[1]
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = int(bgr.strides[0])
        out.data = bgr.tobytes()
        self._img_pub.publish(out)

    def _on_image(self, msg: Image) -> None:
        try:
            bgr = image_to_bgr(msg.data, msg.encoding, msg.height, msg.width)
        except ValueError as e:
            self.get_logger().warn(f'Кадр пропущен: {e}', throttle_duration_sec=5.0)
            return
        det = detect_target_hsv(bgr, **{k: self._p[k] for k in (
            'h_lo', 'h_hi', 's_min', 'v_min', 'min_area', 'max_area_frac')})
        if det is None:
            return
        (x_min, y_min, x_max, y_max), area = det
        out = TargetDetection()
        out.header = msg.header
        out.class_name = self._p['class_name']
        out.confidence = float(min(1.0, area / 2000.0))
        out.x_min, out.y_min, out.x_max, out.y_max = x_min, y_min, x_max, y_max
        self._pub.publish(out)
        self._publish_annotated(bgr, x_min, y_min, x_max, y_max)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
