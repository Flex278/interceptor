"""Модели сенсоров для симуляции (без ROS).

* RadarModel        — дальность и range-rate: GT + гауссов шум (sigma=0.5 м).
                      TODO-HW: mmWave 60 ГГц (реальный радар).
* SyntheticSeeker   — синтетические боксы из геометрии через pinhole-модель:
                      шум центра/размера, пропуски кадров, латентность,
                      отключение камеры по дальности (cam_off_range).
                      TODO-HW: детектор RKNN на RK3588.
* GroundCueModel    — наземное целеуказание (азимут/угол места, 1 Гц, шум).
                      TODO-HW: реальный наземный радар/акустика.

Модели честные: GT используется ТОЛЬКО внутри сенсоров (эмуляция измерения),
в контур управления попадает уже зашумлённое измерение.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

__all__ = ['RadarSample', 'RadarModel', 'Detection', 'SyntheticSeeker',
           'GroundCue', 'GroundCueModel']


@dataclass
class RadarSample:
    t: float
    range_m: float
    range_rate: float      # м/с, >0 — дальность растёт


class RadarModel:
    """Идеальный датчик дальности с гауссовым шумом (sigma=0.5 м).

    TODO-HW: заменить на mmWave 60 ГГц (дальность + range-rate).
    """

    def __init__(self, sigma_range: float = 0.5, sigma_rate: float = 0.5,
                 rate_hz: float = 20.0, seed: int = 0) -> None:
        self.sigma_range = float(sigma_range)
        self.sigma_rate = float(sigma_rate)
        self.period = 1.0 / float(rate_hz)
        self.rng = np.random.default_rng(seed)
        self._next_t: float | None = None
        self.last: RadarSample | None = None

    def observe(self, t: float, p_i, v_i, p_t, v_t) -> RadarSample | None:
        """Новое измерение, если наступил такт радара, иначе None."""
        if self._next_t is None:
            self._next_t = 0.0
        if t + 1e-9 < self._next_t:
            return None
        self._next_t = t + self.period
        r_vec = np.asarray(p_t, float) - np.asarray(p_i, float)
        r = float(np.linalg.norm(r_vec))
        if r > 1e-6:
            u = r_vec / r
            v_rel = np.asarray(v_t, float) - np.asarray(v_i, float)
            # dr/dt = u · v_rel  (range-rate радара; < 0 — сближение)
            rr_true = float(np.dot(u, v_rel))
        else:
            rr_true = 0.0
        r_meas = max(0.0, r + float(self.rng.normal(0.0, self.sigma_range)))
        rr_meas = rr_true + float(self.rng.normal(0.0, self.sigma_rate))
        self.last = RadarSample(t=t, range_m=r_meas, range_rate=rr_meas)
        return self.last


@dataclass
class Detection:
    """Один кадр с детекцией: bbox (центр + размер) в пикселях."""
    t: float              # время съёмки кадра (не время доставки)
    u: float
    v: float
    w: float
    h: float
    conf: float = 1.0


class SyntheticSeeker:
    """Синтетический сикер: bbox из геометрии через pinhole-модель.

    Камера смотрит вперёд по вектору скорости, крен = bank (pn.cam_basis).
    Модель bbox: проекция сферы диаметром target_span (консервативно —
    «размах в обе оси» для кренящейся цели): w = fx·span/r, h = fy·span/r.
    Шум центра/размера (sigma_px), пропуски (dropout), латентность (latency).
    cam_off_range: отключение камеры при дальности < cam_off_range
    (эксперимент «камера выкл.» — радар при этом продолжает работать).
    TODO-HW: заменить на детектор RKNN (реальные кадры) на RK3588.
    """

    def __init__(self, fx: float = 1600.0, fy: float = 1600.0,
                 img_w: int = 1280, img_h: int = 720,
                 target_span: float = 3.5, rate_hz: float = 20.0,
                 sigma_px: float = 1.0, dropout: float = 0.15,
                 latency: float = 0.06, cam_off_range: float | None = None,
                 seed: int = 0) -> None:
        self.fx = float(fx)
        self.fy = float(fy)
        self.img_w = int(img_w)
        self.img_h = int(img_h)
        self.cx = 0.5 * self.img_w
        self.cy = 0.5 * self.img_h
        self.target_span = float(target_span)
        self.period = 1.0 / float(rate_hz)
        self.sigma_px = float(sigma_px)
        self.dropout = float(dropout)
        self.latency = float(latency)
        self.cam_off_range = cam_off_range
        self.rng = np.random.default_rng(seed + 1000)
        self._next_t: float | None = None
        self._queue: list = []
        self.frames = 0
        self.dropped = 0
        self.out_of_fov = 0
        self.cam_off = False

    def project(self, p_i, v_i, bank: float, p_t):
        """Истинная проекция цели: (u, v, w, h, range) или None."""
        from .pn import cam_basis
        R = cam_basis(v_i, bank)
        r_vec = np.asarray(p_t, float) - np.asarray(p_i, float)
        r = float(np.linalg.norm(r_vec))
        if r < 1e-6:
            return None
        lc = R.T @ (r_vec / r)
        if lc[2] <= 0.05:                      # цель позади камеры
            return None
        u = self.cx + self.fx * lc[0] / lc[2]
        v = self.cy + self.fy * lc[1] / lc[2]
        w = self.fx * self.target_span / r
        h = self.fy * self.target_span / r
        return u, v, w, h, r

    def observe(self, t: float, p_i, v_i, bank: float,
                p_t) -> Detection | None:
        """Такт 50 Гц: вернуть доставленную детекцию (или None)."""
        if self._next_t is None:
            self._next_t = 0.0
        if t + 1e-9 >= self._next_t:
            self._next_t = t + self.period
            self.frames += 1
            det = self._frame(t, p_i, v_i, bank, p_t)
            self._queue.append((t + self.latency, det))
            if len(self._queue) > 64:
                self._queue = self._queue[-64:]
        out = None
        while self._queue and self._queue[0][0] <= t + 1e-9:
            _, out = self._queue.pop(0)
        return out

    def _frame(self, t: float, p_i, v_i, bank: float,
               p_t) -> Detection | None:
        pr = self.project(p_i, v_i, bank, p_t)
        if pr is None:
            self.out_of_fov += 1
            return None
        u, v, w, h, r = pr
        if self.cam_off_range is not None and r < self.cam_off_range:
            self.cam_off = True
            self.dropped += 1
            return None
        if self.dropout > 0.0 and self.rng.random() < self.dropout:
            self.dropped += 1
            return None
        n = self.sigma_px
        u += float(self.rng.normal(0.0, n))
        v += float(self.rng.normal(0.0, n))
        w = max(1.0, w + float(self.rng.normal(0.0, n)))
        h = max(1.0, h + float(self.rng.normal(0.0, n)))
        # bbox обрезается краями кадра (как у настоящего детектора)
        x0, x1 = u - 0.5 * w, u + 0.5 * w
        y0, y1 = v - 0.5 * h, v + 0.5 * h
        x0c, x1c = max(0.0, x0), min(float(self.img_w), x1)
        y0c, y1c = max(0.0, y0), min(float(self.img_h), y1)
        if x1c - x0c < 1.0 or y1c - y0c < 1.0:
            self.out_of_fov += 1
            return None
        u = 0.5 * (x0c + x1c)
        v = 0.5 * (y0c + y1c)
        w = x1c - x0c
        h = y1c - y0c
        conf = float(np.clip(1.0 - 0.1 * (w * h) / (self.img_w * self.img_h),
                             0.3, 1.0))
        return Detection(t=t, u=u, v=v, w=w, h=h, conf=conf)


@dataclass
class GroundCue:
    """Наземное целеуказание: азимут (NED, rad) и угол места цели."""
    t: float
    bearing: float
    elev: float
    valid: bool = True


class GroundCueModel:
    """Целеуказание с земли: 1 Гц, шум 2°, возможные пропадания.

    TODO-HW: реальный наземный радар/акустика (сейчас — GT + шум).
    """

    def __init__(self, rate_hz: float = 1.0, sigma_deg: float = 2.0,
                 outage_prob: float = 0.0, seed: int = 0) -> None:
        self.period = 1.0 / float(rate_hz)
        self.sigma = np.radians(float(sigma_deg))
        self.outage_prob = float(outage_prob)
        self.rng = np.random.default_rng(seed + 2000)
        self._next_t: float | None = None
        self.last: GroundCue | None = None

    def observe(self, t: float, p_i, p_t) -> GroundCue | None:
        if self._next_t is None:
            self._next_t = 0.0
        if t + 1e-9 < self._next_t:
            return None
        self._next_t = t + self.period
        r_vec = np.asarray(p_t, float) - np.asarray(p_i, float)
        horiz = float(np.hypot(r_vec[0], r_vec[1]))
        bearing = float(np.arctan2(r_vec[1], r_vec[0]))
        elev = float(np.arctan2(-r_vec[2], max(horiz, 1e-6)))
        valid = not (self.outage_prob > 0.0
                     and self.rng.random() < self.outage_prob)
        if valid:
            bearing += float(self.rng.normal(0.0, self.sigma))
            elev += float(self.rng.normal(0.0, self.sigma))
        self.last = GroundCue(t=t, bearing=bearing, elev=elev, valid=valid)
        return self.last

