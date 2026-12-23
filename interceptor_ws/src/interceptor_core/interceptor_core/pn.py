"""Пропорциональная навигация 3D (NED) — чистая математика без ROS.

Формулы (NED: x=North, y=East, z=Down; м/с, м/с²):

    r_vec = p_target - p_interceptor,  r = |r_vec|,  u = r_vec / r
    v_rel = v_target - v_interceptor
    Vc    = -u · v_rel                      скорость сближения (>0 — сближаемся)
    omega = (u × v_rel) / r                 вектор угловой скорости ЛВ, rad/с
    a_cmd = N · Vc · (omega × u)            команда ускорения, м/с²

Свойство знака: omega × u = du/dt (производная единичного вектора ЛВ), поэтому
команда направлена В СТОРОНУ вращения ЛВ и гасит угловую скорость ЛВ.

Камера (пиксели -> угловая скорость ЛВ):
    alpha = atan((u_px - cx) / fx),  beta = atan((v_px - cy) / fy)
    omega_cam = (-dbeta/dt, +dalpha/dt, 0)   в осях (right, down, forward)
    dalpha/dt = du_px/dt · fx / (fx² + (u_px - cx)²)   (точно, не малоугловое)

Скоростной setpoint из ускорения:
    v_sp = speed_cmd · d + a_perp / k_v      (d — орт текущей скорости)
Именно a/k_v, а НЕ a·dt: у модели «ускорение = k_v · (v_sp - v)» установившееся
ускорение равно ровно a_cmd.

Рецепты (знак PN, a/k_v, rate_limit) сверены с interceptor_demo/pn_math.py.
"""
from __future__ import annotations

import math

import numpy as np

__all__ = [
    'CommandSmoother',
    'cam_basis',
    'clamp_norm',
    'closing_velocity',
    'los_rate_from_pixels',
    'los_rate_vector',
    'ned_from_forward_right',
    'omega_cam_from_pixel_rates',
    'pn_accel_3d',
    'pixel_rate_to_angle_rate',
    'roll_from_quat',
    'rot_from_quat',
    'saturate',
    'slew_limit_vec',
    'velocity_setpoint',
    'yaw_from_quat',
]


def saturate(value: float, limit: float) -> float:
    """Симметричное ограничение скаляра диапазоном [-limit, +limit]."""
    if limit < 0:
        raise ValueError('limit должен быть >= 0')
    return max(-limit, min(limit, float(value)))


def clamp_norm(vec, limit: float) -> np.ndarray:
    """Ограничение вектора по норме (насыщение ускорения/скорости)."""
    v = np.asarray(vec, dtype=float)
    if limit < 0:
        raise ValueError('limit должен быть >= 0')
    n = float(np.linalg.norm(v))
    if n <= limit or n <= 1e-12:
        return v
    return v * (limit / n)


def closing_velocity(u, v_rel) -> float:
    """Скорость сближения Vc = -u · v_rel (м/с; >0 — дистанция сокращается)."""
    return -float(np.dot(np.asarray(u, float), np.asarray(v_rel, float)))


def los_rate_vector(u, v_rel, r: float) -> np.ndarray:
    """Вектор угловой скорости ЛВ: omega = (u × v_rel) / r, rad/с."""
    if r <= 1e-9:
        raise ValueError('r должен быть > 0')
    u = np.asarray(u, dtype=float)
    v_rel = np.asarray(v_rel, dtype=float)
    return np.cross(u, v_rel) / float(r)


def pn_accel_3d(N: float, vc: float, omega, u, a_max: float) -> np.ndarray:
    """Команда 3D-PN: a = N · Vc · (omega × u), насыщение по норме a_max.

    При Vc <= 0 (цель расходится) команда обнуляется — этим занимается
    RE-ATTACK/CPA, а не PN.
    """
    u = np.asarray(u, dtype=float)
    omega = np.asarray(omega, dtype=float)
    vc_eff = max(0.0, float(vc))
    a = float(N) * vc_eff * np.cross(omega, u)
    return clamp_norm(a, a_max)
def pixel_rate_to_angle_rate(p_px: float, dp_px: float, f_px: float) -> float:
    """Точная производная угла по пикселю: d/dt atan(p/f) = dp·f/(f² + p²)."""
    if f_px <= 0:
        raise ValueError('f_px должен быть положительным')
    return float(dp_px) * float(f_px) / (float(f_px) ** 2 + float(p_px) ** 2)


def omega_cam_from_pixel_rates(u_px: float, v_px: float, du_px: float,
                               dv_px: float, fx: float, fy: float,
                               cx: float, cy: float) -> np.ndarray:
    """Угловая скорость ЛВ в осях камеры (right, down, forward), rad/с.

    omega_cam = (-dbeta/dt, +dalpha/dt, 0). Компонента вдоль оси камеры
    (крен) по одному ЛВ не наблюдаема и не нужна PN (omega_par × u = 0).
    """
    dalpha = pixel_rate_to_angle_rate(u_px - cx, du_px, fx)
    dbeta = pixel_rate_to_angle_rate(v_px - cy, dv_px, fy)
    return np.array([-dbeta, dalpha, 0.0], dtype=float)


def los_rate_from_pixels(u_px: float, v_px: float, du_px: float, dv_px: float,
                         fx: float, fy: float, cx: float, cy: float,
                         r_cam_to_ned, omega_cam_frame=None) -> np.ndarray:
    """Точная реконструкция omega ЛВ (перпендикулярная часть) в NED.

    Луч в осях камеры: ray = [(u-cx)/fx, (v-cy)/fy, 1] / |·|; u = R·ray.
    Производная: u_dot = omega_cam × u + R·d(ray)/dt, где omega_cam —
    угловая скорость самой камеры в NED (крен/рыскание/тангаж из гироскопов).
    Тогда omega_los = u × u_dot (перпендикулярная ЛВ часть; компонента вдоль
    ЛВ не наблюдаема и не нужна PN, т.к. omega_par × u = 0).
    """
    if fx <= 0 or fy <= 0:
        raise ValueError('fx/fy должны быть положительными')
    p = (float(u_px) - cx) / float(fx)
    q = (float(v_px) - cy) / float(fy)
    n = math.sqrt(1.0 + p * p + q * q)
    ray = np.array([p / n, q / n, 1.0 / n], dtype=float)
    p_dot = float(du_px) / float(fx)
    q_dot = float(dv_px) / float(fy)
    n_dot = (p * p_dot + q * q_dot) / n
    ray_dot = np.array([
        p_dot / n - p * n_dot / (n * n),
        q_dot / n - q * n_dot / (n * n),
        -n_dot / (n * n),
    ], dtype=float)
    R = np.asarray(r_cam_to_ned, dtype=float)
    u = R @ ray
    u_dot = R @ ray_dot
    if omega_cam_frame is not None:
        u_dot = u_dot + np.cross(np.asarray(omega_cam_frame, float), u)
    return np.cross(u, u_dot)


def velocity_setpoint(v, a_cmd, speed_cmd: float, k_v: float,
                      v_max: float) -> np.ndarray:
    """Скоростной setpoint из команды ускорения (v_sp = speed·d + a_perp/k_v).

    Модель привода: dv/dt = k_v·(v_sp - v). Тогда в установившемся режиме
    поперечное ускорение равно ровно a_cmd (а не a_cmd·dt за шаг).
    """
    if k_v <= 0:
        raise ValueError('k_v должен быть положительным')
    v = np.asarray(v, dtype=float)
    a = np.asarray(a_cmd, dtype=float)
    speed = float(np.linalg.norm(v))
    if speed > 1e-3:
        d = v / speed
    else:
        na = float(np.linalg.norm(a))
        d = a / na if na > 1e-9 else np.array([1.0, 0.0, 0.0])
    a_perp = a - float(np.dot(a, d)) * d
    v_sp = d * float(speed_cmd) + a_perp / float(k_v)
    return clamp_norm(v_sp, v_max)


def slew_limit_vec(prev, cmd, max_delta: float) -> np.ndarray:
    """Ограничение изменения вектора команды за шаг (анти-скачок setpoint)."""
    if max_delta < 0:
        raise ValueError('max_delta должен быть >= 0')
    prev = np.asarray(prev, dtype=float)
    cmd = np.asarray(cmd, dtype=float)
    return prev + clamp_norm(cmd - prev, max_delta)


class CommandSmoother:
    """Сглаживание скоростного setpoint: норма приращения за шаг <= max_dv."""

    def __init__(self, init, max_dv: float) -> None:
        if max_dv <= 0:
            raise ValueError('max_dv должен быть положительным')
        self.max_dv = float(max_dv)
        self.prev = np.asarray(init, dtype=float).copy()
        self.max_delta_seen = 0.0

    def apply(self, cmd) -> np.ndarray:
        cmd = np.asarray(cmd, dtype=float)
        out = slew_limit_vec(self.prev, cmd, self.max_dv)
        self.max_delta_seen = max(self.max_delta_seen,
                                  float(np.linalg.norm(out - self.prev)))
        self.prev = out
        return out.copy()

    def reset(self, init) -> None:
        self.prev = np.asarray(init, dtype=float).copy()
        self.max_delta_seen = 0.0

def cam_basis(v, bank: float = 0.0) -> np.ndarray:
    """Матрица R_cam_to_ned: камера смотрит вперёд по скорости, крен = bank.

    Оси камеры (right, down, forward) -> столбцы R в NED. bank > 0 — правое
    крыло вниз (крен вправо), как в PX4 (FRD).
    """
    v = np.asarray(v, dtype=float)
    speed = float(np.linalg.norm(v))
    if speed < 1e-6:
        e_f = np.array([1.0, 0.0, 0.0])
    else:
        e_f = v / speed
    down = np.array([0.0, 0.0, 1.0])
    r0 = np.cross(down, e_f)
    nr = float(np.linalg.norm(r0))
    if nr < 1e-6:                       # вертикальный полёт — произвольный орт
        r0 = np.array([0.0, 1.0, 0.0])
    else:
        r0 = r0 / nr
    d0 = np.cross(e_f, r0)
    c, s = math.cos(bank), math.sin(bank)
    e_r = c * r0 + s * d0
    e_d = -s * r0 + c * d0
    return np.column_stack([e_r, e_d, e_f])


def yaw_from_quat(q) -> float:
    """Рыскание (rad) из кватерниона [w, x, y, z] (NED->FRD, как в PX4)."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def roll_from_quat(q) -> float:
    """Крен (rad) из кватерниона [w, x, y, z] (правое крыло вниз > 0)."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))


def rot_from_quat(q) -> np.ndarray:
    """Матрица поворота NED->FRD из кватерниона PX4 [w, x, y, z]."""
    w, x, y, z = (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def ned_from_forward_right(yaw: float, v_forward: float,
                           v_right: float) -> tuple[float, float]:
    """Скорость в NED из компонент «вперёд/вправо» относительно курса yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    vx = v_forward * c - v_right * s
    vy = v_forward * s + v_right * c
    return vx, vy

