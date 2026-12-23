"""Конвертация ROS Image -> numpy BGR (без cv_bridge, только numpy)."""
from __future__ import annotations

import numpy as np


def image_to_bgr(data, encoding: str, height: int, width: int) -> np.ndarray:
    """sensor_msgs/Image -> BGR uint8 (H, W, 3).

    Внимание: для bgr8/rgb8 возвращается массив-представление буфера
    (read-only) — для рисования нужна копия (см. detector._publish_annotated).
    """
    if encoding in ('bgr8', '8UC3'):
        img = np.frombuffer(bytes(data), dtype=np.uint8)
        return img.reshape(height, width, 3)
    if encoding == 'rgb8':
        img = np.frombuffer(bytes(data), dtype=np.uint8)
        return img.reshape(height, width, 3)[:, :, ::-1]
    if encoding in ('mono8', '8UC1'):
        img = np.frombuffer(bytes(data), dtype=np.uint8)
        return np.repeat(img.reshape(height, width, 1), 3, axis=2)
    raise ValueError(f'Неподдерживаемая кодировка кадра: {encoding}')
