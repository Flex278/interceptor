"""Точечная 3-DOF симуляция эпизода перехвата (без ROS).

Цель: крылатый дрон типа «Шахед-136/Гербера-2» — 50 м/с, высота 60 м,
прямолинейный маршрут с эпизодическими S-манёврами (ампл. 150 м, период 20 с)
на последних 2 км маршрута.

Перехватчик: точечная 3-DOF динамика dv/dt = clamp(k_v·(v_sp - v), a_max),
управление — GuidanceLoop (50 Гц), на вход только измерения сенсоров.
Попадание по ТЗ: минимальная дистанция < 1 м; приёмка Pk: < 5 м.

Метрики эпизода считаются по GT (это харнесс, в контур управления GT не идёт).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .loop import GuidanceLoop, LoopConfig, OwnState
from .pn import cam_basis, clamp_norm, los_rate_vector
from .sensors import GroundCueModel, RadarModel, SyntheticSeeker
from .state_machine import FINAL, LOST, TERMINAL

__all__ = ['TargetConfig', 'InterceptorConfig', 'EpisodeConfig',
           'EpisodeResult', 'TargetKinematics', 'run_episode',
           'segment_min_distance']

G = 9.81


@dataclass
class TargetConfig:
    speed: float = 50.0
    altitude: float = 60.0
    s_maneuver: bool = True
    s_amp: float = 150.0
    s_period: float = 20.0
    s_window: float = 2000.0       # последние 2 км маршрута
    route_length: float = 4000.0
    a_lat_max: float = 20.0        # ограничение бокового ускорения цели


@dataclass
class InterceptorConfig:
    speed: float = 70.0
    a_max: float = 30.0
    k_v: float = 4.0
    r0: float = 1200.0             # начальная дальность (визуальный захват)
    alt_offset: tuple = (20.0, 50.0)   # превышение над целью, м
    aspect_deg: float = 160.0      # угол «курс цели -> на перехватчик»
    az_jitter_deg: float = 6.0
    max_bank_deg: float = 60.0


@dataclass
class EpisodeConfig:
    seed: int = 0
    t_max: float = 90.0
    control_dt: float = 0.02
    substeps: int = 4
    cam_off_range: float | None = None
    N: float = 4.0
    s_maneuver: bool = True
    auto_lock: bool = True         # заглушка оператора: авто-подтверждение
    debug: bool = False            # писать трассу в EpisodeResult.trace
    target: TargetConfig = field(default_factory=TargetConfig)
    interceptor: InterceptorConfig = field(default_factory=InterceptorConfig)
    loop: LoopConfig = field(default_factory=LoopConfig)
    dropout: float = 0.15
    sigma_px: float = 1.0
    latency: float = 0.06
    radar_sigma: float = 0.5


@dataclass
class EpisodeResult:
    seed: int
    cam_off_range: float | None
    N: float
    s_maneuver: bool
    min_dist: float = float('inf')
    hit_1m: bool = False
    pk_5m: bool = False
    t_end: float = 0.0
    hit_time: float | None = None
    attempts: int = 0
    lost_time: float = 0.0
    lost_frac: float = 0.0
    max_dv_step: float = 0.0
    terminal_range: float | None = None
    final_range: float | None = None
    transitions: list = field(default_factory=list)
    trace: list = field(default_factory=list)


def segment_min_distance(p0, v_rel0, dt: float) -> float:
    """Минимум |p0 + v_rel0·t| на отрезке t in [0, dt] (непрерывный CPA)."""
    p0 = np.asarray(p0, float)
    v = np.asarray(v_rel0, float)
    vv = float(np.dot(v, v))
    if vv < 1e-12:
        return float(np.linalg.norm(p0))
    t = -float(np.dot(p0, v)) / vv
    t = max(0.0, min(dt, t))
    return float(np.linalg.norm(p0 + v * t))


class TargetKinematics:
    """Цель: 50 м/с, высота 60 м, S-манёвры на последних 2 км маршрута.

    Манёвр — «skid-to-turn»: боковое ускорение a_lat(t) = -a0·sin(ω·t + φ),
    a0 = min(A·ω², a_lat_max); курс меняется как dψ/dt = a_lat / V.
    При A=150 м, T=20 с: a0 = 14.8 м/с² (1.5 g), фактическая амплитуда
    бокового отклонения ≈ A.
    """

    def __init__(self, cfg: TargetConfig, phase: float = 0.0) -> None:
        self.cfg = cfg
        self.omega = 2.0 * math.pi / cfg.s_period
        self.a0 = min(cfg.s_amp * self.omega ** 2, cfg.a_lat_max)
        self.phase = float(phase)
        self.s = cfg.route_length - cfg.s_window
        self.t_man = 0.0
        self.heading = 0.0
        self.p = np.array([0.0, 0.0, -cfg.altitude], dtype=float)
        self.v = np.array([cfg.speed, 0.0, 0.0], dtype=float)

    def a_lat(self) -> float:
        """Боковое ускорение цели (м/с², вправо > 0) в окне манёвра."""
        c = self.cfg
        if not c.s_maneuver:
            return 0.0
        s_end = c.route_length
        if self.s < s_end - c.s_window or self.s > s_end:
            return 0.0
        return -self.a0 * math.sin(self.omega * self.t_man + self.phase)

    def step(self, dt: float) -> None:
        c = self.cfg
        a = self.a_lat()
        self.heading += (a / c.speed) * dt
        self.t_man += dt
        self.s += c.speed * dt
        ch, sh = math.cos(self.heading), math.sin(self.heading)
        self.v = np.array([c.speed * ch, c.speed * sh, 0.0], dtype=float)
        self.p = self.p + self.v * dt
        self.p[2] = -c.altitude


def _bank_from_accel(v, a, max_bank: float) -> float:
    """Крен из бокового ускорения: bank = atan(a_right / g), |bank|<=max."""
    speed = float(np.linalg.norm(v))
    if speed < 1e-3:
        return 0.0
    vhat = v / speed
    e_r = np.cross(np.array([0.0, 0.0, 1.0]), vhat)
    nr = float(np.linalg.norm(e_r))
    if nr < 1e-6:
        return 0.0
    e_r = e_r / nr
    a_right = float(np.dot(a, e_r))
    bank = math.atan2(a_right, G)
    return max(-max_bank, min(max_bank, bank))


def omega_from_rotations(r_prev, r_now, dt: float) -> np.ndarray:
    """Вектор угловой скорости кадра: R_now · R_prevᵀ = exp(ω·dt), малое dt."""
    dR = np.asarray(r_now, float) @ np.asarray(r_prev, float).T
    return np.array([dR[2, 1] - dR[1, 2],
                     dR[0, 2] - dR[2, 0],
                     dR[1, 0] - dR[0, 1]], dtype=float) / (2.0 * max(dt, 1e-9))


class TrackingGimbal:
    """Гиростабилизированный сикер: боресcайт следит за ЛВ с лагом tau.

    Реальный сикер — гиростабилизированная платформа: ЛВ измеряется
    относительно инерциальной базы (гимбал), поэтому шум пикселей не
    складывается с собственной угловой скоростью борта. Модель: направление
    боресcайта u_g догоняет ЛВ по апериодическому звену 1-го порядка.
    """

    def __init__(self, tau: float = 0.05) -> None:
        self.tau = float(tau)
        self.u = None

    def point(self, los, dt: float = 0.02) -> None:
        los = np.asarray(los, float)
        los = los / float(np.linalg.norm(los))
        if self.u is None:
            self.u = los.copy()
            return
        k = 1.0 - math.exp(-max(1e-4, dt) / self.tau)
        self.u = self.u + k * (los - self.u)
        self.u = self.u / float(np.linalg.norm(self.u))



def run_episode(cfg: EpisodeConfig) -> EpisodeResult:
    """Один эпизод перехвата. GT — только в сенсорах и метриках."""
    from dataclasses import replace
    rng = np.random.default_rng(cfg.seed)
    tc, ic = replace(cfg.target, s_maneuver=cfg.s_maneuver), cfg.interceptor
    lc = replace(cfg.loop, N=cfg.N, control_dt=cfg.control_dt,
                 cam_period=1.0 / 20.0)
    res = EpisodeResult(seed=cfg.seed, cam_off_range=cfg.cam_off_range,
                        N=cfg.N, s_maneuver=tc.s_maneuver)

    # --- цель ---
    tgt = TargetKinematics(tc, phase=float(rng.uniform(0.0, 2.0 * math.pi)))
    p_t, v_t = tgt.p.copy(), tgt.v.copy()

    # --- перехватчик: визуальный захват (борт смотрит на цель) ---
    aspect = math.radians(ic.aspect_deg + float(
        rng.uniform(-ic.az_jitter_deg, ic.az_jitter_deg)))
    alt_off = float(rng.uniform(*ic.alt_offset))
    dir_t2i = np.array([math.cos(aspect), math.sin(aspect), 0.0])
    p_i = p_t + ic.r0 * dir_t2i + np.array([0.0, 0.0, -alt_off])
    los0 = p_t - p_i
    v_i = ic.speed * los0 / float(np.linalg.norm(los0))
    a_i = np.zeros(3)
    bank = 0.0
    max_bank = math.radians(ic.max_bank_deg)

    seeker = SyntheticSeeker(
        fx=lc.fx, fy=lc.fy, img_w=lc.img_w, img_h=lc.img_h,
        rate_hz=1.0 / lc.cam_period, sigma_px=cfg.sigma_px,
        dropout=cfg.dropout, latency=cfg.latency,
        cam_off_range=cfg.cam_off_range, seed=cfg.seed)
    radar = RadarModel(sigma_range=cfg.radar_sigma, sigma_rate=0.5,
                       rate_hz=20.0, seed=cfg.seed)
    cue = GroundCueModel(rate_hz=1.0, sigma_deg=2.0, seed=cfg.seed)
    loop = GuidanceLoop(lc, init_velocity=v_i)

    dt_c = cfg.control_dt
    n_sub = max(1, int(cfg.substeps))
    h = dt_c / n_sub
    t = 0.0
    min_dist = float('inf')
    # Сикер — гиростабилизированная платформа (гимбал) с лагом tau: боресcайт
    # следит за ЛВ, поэтому цель держится около центра кадра, а угловая скорость
    # ЛВ измеряется относительно инерциальной базы (как у реального сикера).
    # Крен борта на кадр не влияет (стабилизация по крену).
    gimbal = TrackingGimbal(tau=0.05)
    bank_cam = 0.0
    r_cam_prev = None
    while t < cfg.t_max - 1e-9:
        los_now = p_t - p_i
        gimbal.point(los_now / float(np.linalg.norm(los_now)), dt_c)
        r_cam = cam_basis(gimbal.u, bank_cam)
        if r_cam_prev is None:
            r_cam_prev = r_cam
        det = seeker.observe(t, p_i, gimbal.u, bank_cam, p_t)
        rs = radar.observe(t, p_i, v_i, p_t, v_t)
        c_out = cue.observe(t, p_i, p_t)
        omega_cam = omega_from_rotations(r_cam_prev, r_cam, dt_c)
        r_cam_prev = r_cam
        own = OwnState(p=p_i.copy(), v=v_i.copy(),
                       r_cam_to_ned=r_cam, omega_cam_frame=omega_cam)
        out = loop.update(t, own, det=det, radar=rs,
                          auto_lock=cfg.auto_lock, cue=c_out)
        if out.event and out.state == TERMINAL:
            if res.terminal_range is None:
                res.terminal_range = float(np.linalg.norm(p_t - p_i))
        if out.state == FINAL and res.final_range is None:
            res.final_range = float(np.linalg.norm(p_t - p_i))
        if out.state == LOST:
            res.lost_time += dt_c
        prev_bank = bank
        if cfg.debug:
            ku, kv = loop.kf.center if loop.kf.initialized else (-1.0, -1.0)
            pr = seeker.project(p_i, gimbal.u, bank_cam, p_t)
            tu, tv = (pr[0], pr[1]) if pr is not None else (-1.0, -1.0)
            rv = p_t - p_i
            rr = float(np.linalg.norm(rv))
            om_true = los_rate_vector(rv / rr, v_t - v_i, rr)
            res.trace.append((
                t, out.state, rr,
                float(np.linalg.norm(out.omega_ned)), out.vc,
                float(np.linalg.norm(out.a_cmd)), ku, kv,
                loop.bbox_h_frac, tu, tv, bank, loop.kf.velocity[0],
                loop.kf.velocity[1], om_true, out.omega_ned.copy(),
                float(np.linalg.norm(v_i)), p_i.copy(), p_t.copy()))

        for _ in range(n_sub):
            min_dist = min(min_dist, segment_min_distance(
                p_t - p_i, v_t - v_i, h))
            a_i = clamp_norm(lc.k_v * (out.v_sp - v_i), lc.a_max)
            p_i = p_i + v_i * h
            v_i = v_i + a_i * h
            tgt.step(h)
            p_t, v_t = tgt.p, tgt.v
        bank = _bank_from_accel(v_i, a_i, max_bank)
        t += dt_c
        if loop.sm.hit:
            res.hit_time = t
            break


    res.min_dist = float(min_dist)
    res.hit_1m = bool(min_dist < 1.0)
    res.pk_5m = bool(min_dist < 5.0)
    res.t_end = float(t)
    res.attempts = int(loop.sm.attempts)
    res.lost_frac = res.lost_time / max(1e-6, t)
    res.max_dv_step = float(loop.smoother.max_delta_seen)
    res.transitions = list(loop.sm.log)
    return res

