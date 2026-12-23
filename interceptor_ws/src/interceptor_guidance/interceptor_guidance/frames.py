"""Преобразования кадров для guidance_node (ENU MAVROS <-> NED ядро)."""
from __future__ import annotations

import math

import numpy as np

__all__ = ['enu_to_ned', 'ned_to_enu', 'yaw_enu_to_ned', 'yaw_ned_to_enu',
           'quat_to_rot', 'rot_enu_flu_to_ned_frd']


def enu_to_ned(p):
    """Точка/вектор ENU -> NED."""
    return (float(p[1]), float(p[0]), -float(p[2]))


def ned_to_enu(p):
    """Точка/вектор NED -> ENU."""
    return (float(p[1]), float(p[0]), -float(p[2]))


def yaw_enu_to_ned(yaw_enu: float) -> float:
    """Курс ENU (0 = восток, CCW) -> NED (0 = север, CW)."""
    return math.pi / 2.0 - float(yaw_enu)


def yaw_ned_to_enu(yaw_ned: float) -> float:
    """Курс NED -> ENU."""
    return math.pi / 2.0 - float(yaw_ned)


def quat_to_rot(q) -> np.ndarray:
    """Матрица поворота из кватерниона (x, y, z, w) — как в geometry_msgs."""
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def rot_enu_flu_to_ned_frd(r_enu_flu) -> np.ndarray:
    """R_enu_flu (MAVROS) -> R_ned_frd: C · R · C, C = swap(N,E)·flip(D)."""
    C = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    return C @ np.asarray(r_enu_flu, float) @ C
