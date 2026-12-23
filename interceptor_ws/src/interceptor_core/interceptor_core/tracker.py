"""Трекеры цели по bbox: Калман (центр+размер) и центроидный (TERMINAL).

* BboxKalman   — 8-состояние [u,v,w,h,du,dv,dw,dh], измерение (u,v,w,h);
                 пропуски кадров до max_misses идут как predict-only;
                 после max_misses трек считается устаревшим (stale);
* CentroidTracker — центроидный трекер терминальной фазы: EMA скорости
                 центра bbox; по оси, обрезанной краем кадра, скорость НЕ
                 обновляется (коастинг) — обрезанный bbox врёт по центру;
* SourceCrossfade — кроссфейд источников LOS-rate за crossfade_time (0.5 с).

Пиксели: u вправо, v ВНИЗ (как в изображении). Скорости — px/с.
"""
from __future__ import annotations

import numpy as np

__all__ = ['BboxKalman', 'CentroidTracker', 'SourceCrossfade']


class BboxKalman:
    """Калман постоянной скорости на центр и размер bbox.

    Состояние x = [u, v, w, h, du, dv, dw, dh]:
      u, v — центр bbox (px); w, h — ширина/высота (px);
      du, dv, dw, dh — их скорости (px/с).
    Шум процесса задаётся СКО манёвра центра q_accel (px/с²) и размера
    q_size (px/с²); шум измерения (R) — СКО центра и размера (px).
    """

    def __init__(self, q_accel: float = 900.0, q_size: float = 400.0,
                 r_center: float = 4.0, r_size: float = 6.0,
                 max_misses: int = 5) -> None:
        self.q_accel = float(q_accel)
        self.q_size = float(q_size)
        self.r_center = float(r_center)
        self.r_size = float(r_size)
        self.max_misses = int(max_misses)
        self.x = np.zeros(8, dtype=float)
        self.P = np.eye(8) * 400.0
        self.t: float | None = None
        self.missed = 0
        self._init = False
        self._H = np.zeros((4, 8), dtype=float)
        self._H[0, 0] = self._H[1, 1] = self._H[2, 2] = self._H[3, 3] = 1.0
        self._R = np.diag([self.r_center ** 2, self.r_center ** 2,
                           self.r_size ** 2, self.r_size ** 2])

    # ---- внутреннее ----
    def _F(self, dt: float) -> np.ndarray:
        F = np.eye(8)
        for i in range(4):
            F[i, i + 4] = dt
        return F

    def _Q(self, dt: float) -> np.ndarray:
        q2 = np.diag([self.q_accel ** 2, self.q_accel ** 2,
                      self.q_size ** 2, self.q_size ** 2])
        F1 = np.zeros((8, 4))
        for i in range(4):
            F1[i, i] = 0.5 * dt * dt
            F1[i + 4, i] = dt
        return F1 @ q2 @ F1.T

    def reset(self) -> None:
        self.x = np.zeros(8, dtype=float)
        self.P = np.eye(8) * 400.0
        self.missed = 0
        self._init = False
        self.t = None

    def predict(self, t: float) -> None:
        """Прогноз на момент t (без коррекции) — вызывается каждый такт."""
        if not self._init:
            return
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0:
            return
        self.t = t
        F = self._F(dt)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self._Q(dt)

    def update(self, u: float, v: float, w: float, h: float, t: float) -> None:
        """Коррекция измерением (u,v,w,h) в момент t."""
        z = np.array([u, v, w, h], dtype=float)
        if not self._init:
            self.x = np.array([u, v, w, h, 0.0, 0.0, 0.0, 0.0], dtype=float)
            self.P = np.diag([self.r_center ** 2, self.r_center ** 2,
                              self.r_size ** 2, self.r_size ** 2,
                              900.0, 900.0, 900.0, 900.0])
            self.t = t
            self._init = True
            self.missed = 0
            return
        self.predict(t)
        H, R = self._H, self._R
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(8) - K @ H) @ self.P
        self.missed = 0

    def miss(self, t: float) -> None:
        """Кадр без детекции: только прогноз, счётчик пропусков +1."""
        if not self._init:
            return
        self.predict(t)
        self.missed += 1

    # ---- свойства ----
    @property
    def initialized(self) -> bool:
        return self._init

    @property
    def stale(self) -> bool:
        return (not self._init) or self.missed > self.max_misses

    @property
    def center(self) -> tuple[float, float]:
        return float(self.x[0]), float(self.x[1])

    @property
    def size(self) -> tuple[float, float]:
        return float(self.x[2]), float(self.x[3])

    @property
    def velocity(self) -> tuple[float, float]:
        """Скорость центра в кадре (du, dv), px/с."""
        return float(self.x[4]), float(self.x[5])

    @property
    def size_velocity(self) -> tuple[float, float]:
        return float(self.x[6]), float(self.x[7])


class CentroidTracker:
    """Центроидный трекер терминальной фазы (bbox большой, часто обрезан).

    Оценка: позиция центра (u, v) и EMA скорости (du, dv), px/с.
    По оси, где bbox упирается в край кадра (clipped), измерение центра
    смещено -> скорость по этой оси не обновляется (coasting), позиция
    прогнозируется по последней оценке скорости.
    """

    def __init__(self, img_w: int, img_h: int, alpha: float = 0.5,
                 max_coast: float = 0.5) -> None:
        self.img_w = int(img_w)
        self.img_h = int(img_h)
        self.alpha = float(alpha)
        self.max_coast = float(max_coast)
        self.u = 0.0
        self.v = 0.0
        self.du = 0.0
        self.dv = 0.0
        self.t: float | None = None
        self._init = False
        self.clipped = (False, False)

    def reset(self) -> None:
        self.u = self.v = self.du = self.dv = 0.0
        self.t = None
        self._init = False

    @property
    def initialized(self) -> bool:
        return self._init

    @property
    def position(self) -> tuple[float, float]:
        return self.u, self.v

    @property
    def velocity(self) -> tuple[float, float]:
        return self.du, self.dv

    def predict(self, t: float) -> None:
        """Довести позицию центра до момента t по оценке скорости."""
        if not self._init or self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0:
            return
        if dt <= self.max_coast:
            self.u += self.du * dt
            self.v += self.dv * dt
        self.t = t

    def update(self, u: float, v: float, w: float, h: float, t: float) -> None:
        """Измерение (u,v,w,h) — центр и размер bbox в пикселях."""
        x_min, y_min = u - 0.5 * w, v - 0.5 * h
        x_max, y_max = u + 0.5 * w, v + 0.5 * h
        cx = x_min <= 0.5 or x_max >= self.img_w - 0.5
        cy = y_min <= 0.5 or y_max >= self.img_h - 0.5
        self.clipped = (cx, cy)
        if not self._init:
            self.u, self.v = float(u), float(v)
            self.du = self.dv = 0.0
            self.t = t
            self._init = True
            return
        dt = t - self.t if self.t is not None else 0.0
        if dt > 1e-4:
            du_m = (u - self.u) / dt
            dv_m = (v - self.v) / dt
            a = self.alpha
            if not cx:
                self.du += a * (du_m - self.du)
            if not cy:
                self.dv += a * (dv_m - self.dv)
        # позиция: при обрезании доверяем прогнозу, иначе измерению
        if not cx:
            self.u = float(u)
        if not cy:
            self.v = float(v)
        self.t = t


class SourceCrossfade:
    """Кроссфейд источников LOS-rate за fixed время (по умолчанию 0.5 с).

    alpha: 0 — первый источник (Калман/нейросеть), 1 — второй (центроид).
    Переключение начинается только по явному start(); до этого alpha = 0.
    """

    def __init__(self, duration: float = 0.5) -> None:
        self.duration = max(1e-3, float(duration))
        self.active = False
        self.t0: float | None = None

    def start(self, t: float) -> None:
        if not self.active:
            self.active = True
            self.t0 = float(t)

    def alpha(self, t: float) -> float:
        if not self.active or self.t0 is None:
            return 0.0
        return min(1.0, max(0.0, (float(t) - self.t0) / self.duration))

    def blend(self, w_a, w_b, t: float) -> np.ndarray:
        a = self.alpha(t)
        wa = np.asarray(w_a, dtype=float)
        wb = np.asarray(w_b, dtype=float)
        return (1.0 - a) * wa + a * wb

    def reset(self) -> None:
        self.active = False
        self.t0 = None

