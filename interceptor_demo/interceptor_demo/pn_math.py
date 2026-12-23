"""Чистая математика наведения interceptor_demo (без ROS — тестируется pytest).

Состав:
  * BboxKalman4            — фильтр Калмана постоянной скорости для центра bbox;
  * roll_compensate_px     — проекция скорости цели в кадре на «горизонтальную»
                             ось с учётом собственного крена;
  * los_rate_from_px       — скорость цели в кадре (px/с) -> угловая скорость ЛВ;
  * pn_accel               — классический PN: a = N * Vc * lambda_dot;
  * accel_to_lat_vel       — командное ускорение -> скоростная команда (a/k_v);
  * yaw_from_quat          — рыскание из кватерниона PX4 [w, x, y, z];
  * ned_from_forward_right — вектор «вперёд/вправо» -> (vx, vy) в NED;
  * saturate               — симметричное ограничение;
  * rate_limit_step        — защита от скачка команды за шаг.

Единицы: px/сек, rad/сек, м/с, м/с². NED: x=North, y=East, z=Down.
Экран: u вправо (px), v ВНИЗ (px) — рост v означает смещение цели вниз в кадре.
"""
from __future__ import annotations

import math

import numpy as np

__all__ = [
    'BboxKalman4',
    'accel_to_lat_vel',
    'los_rate_from_px',
    'ned_from_forward_right',
    'pn_accel',
    'rate_limit_step',
    'roll_compensate_px',
    'saturate',
    'yaw_from_quat',
]


class BboxKalman4:
    """Фильтр Калмана постоянной скорости для центра bbox.

    Состояние x = [u, v, du, dv]; измерение — (u, v) в пикселях.
    du, dv — скорость цели в кадре (px/с). Модель: скорость постоянна за шаг,
    шум процесса задаёт манёвренность цели (q_accel, px/с²).
    """

    def __init__(self, q_accel: float = 900.0, r_meas: float = 25.0) -> None:
        # q_accel: СКО манёвра цели в кадре (px/с²); r_meas: дисперсия шума
        # центра bbox (px²) — дрожание детектора.
        self.q_accel = float(q_accel)
        self.r_meas = float(r_meas)
        self.x = np.zeros(4, dtype=float)          # [u, v, du, dv]
        self.P = np.diag([400.0, 400.0, 400.0, 400.0])
        self._init = False

    def predict(self, dt: float) -> None:
        if dt <= 0:
            return
        F = np.array([[1.0, 0.0, dt, 0.0],
                      [0.0, 1.0, 0.0, dt],
                      [0.0, 0.0, 1.0, 0.0],
                      [0.0, 0.0, 0.0, 1.0]])
        B = np.array([[0.5 * dt * dt, 0.0],
                      [0.0, 0.5 * dt * dt],
                      [dt, 0.0],
                      [0.0, dt]])
        Q = (self.q_accel ** 2) * (B @ B.T)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, u: float, v: float) -> None:
        H = np.array([[1.0, 0.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0, 0.0]])
        R = self.r_meas * np.eye(2)
        z = np.array([u, v], dtype=float)
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P

    def step(self, u: float, v: float, dt: float) -> tuple[float, float, float, float]:
        """Один шаг фильтра; возвращает (u, v, du, dv) после обновления."""
        if not self._init:
            self.x = np.array([float(u), float(v), 0.0, 0.0])
            self.P = np.diag([100.0, 100.0, 900.0, 900.0])
            self._init = True
            return float(self.x[0]), float(self.x[1]), 0.0, 0.0
        self.predict(dt)
        self.update(u, v)
        return float(self.x[0]), float(self.x[1]), float(self.x[2]), float(self.x[3])

    @property
    def pixel_velocity(self) -> tuple[float, float]:
        """Текущая оценка скорости цели в кадре (du, dv), px/с."""
        return float(self.x[2]), float(self.x[3])

    def reset(self) -> None:
        """Сброс (потеря захвата на долгое время — фильтр начинает заново)."""
        self._init = False
        self.x = np.zeros(4, dtype=float)
        self.P = np.diag([400.0, 400.0, 400.0, 400.0])

def roll_compensate_px(du: float, dv: float, roll: float) -> tuple[float, float]:
    """Вращение вектора скорости цели в кадре на угол -roll (компенсация крена).

    При крене камеры «мировая горизонталь» наклоняется в кадре; проекция
    вектора скорости на наклонную ось даёт угловую скорость ЛВ по рысканию,
    не загрязнённую собственным креном:
        du_comp =  du*cos(roll) + dv*sin(roll)
        dv_comp = -du*sin(roll) + dv*cos(roll)
    При roll=0 тождественно (du, dv). Знак поправки сверяется
    интеграционным тестом в симуляции (День 3, PN sign test).
    """
    c, s = math.cos(roll), math.sin(roll)
    return du * c + dv * s, -du * s + dv * c


def los_rate_from_px(px_per_sec: float, focal_px: float) -> float:
    """Скорость цели в кадре (px/с) -> угловая скорость ЛВ (rad/с).

    Для малых углов omega = (px/сек) / fx.
    """
    if focal_px <= 0:
        raise ValueError('focal_px должен быть положительным')
    return px_per_sec / float(focal_px)


def pn_accel(N: float, v_closing: float, los_rate: float) -> float:
    """Классическая пропорциональная навигация: a = N * Vc * lambda_dot.

    Знак los_rate задаёт сторону доворота; Vc = -d(r)/dt (скорость сближения).
    """
    return float(N) * float(v_closing) * float(los_rate)


def accel_to_lat_vel(a_cmd: float, k_v: float) -> float:
    """Перевод командного ускорения в скоростную команду: v_lat = a_cmd / k_v.

    Именно a/k_v, НЕ a*dt: интегрирование a*dt по времени цикла не даёт
    доворота на последних метрах (известная ошибка петли).
    """
    if k_v <= 0:
        raise ValueError('k_v должен быть положительным')
    return a_cmd / float(k_v)


def yaw_from_quat(q) -> float:
    """Рыскание (rad) из кватерниона PX4 VehicleAttitude.q = [w, x, y, z] (NED->FRD)."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def roll_from_quat(q) -> float:
    """Крен (rad) из кватерниона PX4 [w, x, y, z] (NED->FRD, правое крыло вниз > 0)."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))


def ned_from_forward_right(yaw: float, v_forward: float,
                           v_right: float) -> tuple[float, float]:
    """Скорость в NED из компонент «вперёд/вправо» относительно курса yaw.

    forward = (cos yaw, sin yaw); right = (-sin yaw, cos yaw).
    Проверка: yaw=0 (курс на север) -> right = восток = (0, 1).
    """
    c, s = math.cos(yaw), math.sin(yaw)
    vx = v_forward * c - v_right * s
    vy = v_forward * s + v_right * c
    return vx, vy


def saturate(value: float, limit: float) -> float:
    """Симметричное ограничение значения диапазоном [-limit, +limit]."""
    if limit < 0:
        raise ValueError('limit должен быть >= 0')
    return max(-limit, min(limit, float(value)))


def rate_limit_step(prev: float, cmd: float, max_delta: float) -> float:
    """Ограничение изменения команды за шаг (анти-скачок setpoint)."""
    if max_delta < 0:
        raise ValueError('max_delta должен быть >= 0')
    d = cmd - prev
    return prev + max(-max_delta, min(max_delta, d))

