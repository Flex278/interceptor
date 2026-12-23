"""Собранная петля наведения без ROS: сенсоры -> трекер -> PN -> setpoint.

GuidanceLoop — то, что используют и точечный симулятор эпизода (episode.py),
и rclpy-нода interceptor_guidance/guidance_node.py. Никакого GT внутри:
на вход идут только измерения (детекции, радар, целеуказание) и собственная
телеметрия (позиция, скорость, ориентация камеры, угловая скорость камеры).

Порядок такта (50 Гц):
  1) кадр камеры (или пропуск) -> Калман (центр+размер) и центроидный трекер;
  2) пиксели + гироскопы -> omega ЛВ в NED (Калман / центроид / кроссфейд);
  3) радар -> дальность и Vc;
  4) машина состояний (6 состояний) -> команда по состоянию:
       SEARCH    — удержание курса/скорости (ручной подлёт оператора);
       STRIKE    — 3D-PN по omega ЛВ, Vc из радара;
       TERMINAL  — PN с кроссфейдом источника omega (0.5 с);
       FINAL     — удержание последней команды PN (трекер не влияет);
       LOST      — удержание последней команды PN (радар продолжает вести);
       RE_ATTACK — разворот на целеуказание с максимальным ускорением;
  5) ускорение -> скоростной setpoint (a/k_v) -> slew-лимитер (< 2 м/с/шаг).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .pn import (
    CommandSmoother,
    cam_basis,
    closing_velocity,
    los_rate_from_pixels,
    los_rate_vector,
    pn_accel_3d,
    velocity_setpoint,
)
from .state_machine import (
    FINAL,
    LOST,
    RE_ATTACK,
    SEARCH,
    STRIKE,
    TERMINAL,
    Observation,
    SmConfig,
    StateMachine,
)
from .tracker import BboxKalman, CentroidTracker, SourceCrossfade

__all__ = ['LoopConfig', 'OwnState', 'LoopOutput', 'GuidanceLoop']


@dataclass
class LoopConfig:
    N: float = 4.0
    bbox_terminal_frac: float = 0.35
    final_dist: float = 15.0
    hit_dist: float = 1.0
    v_cruise: float = 70.0
    v_max: float = 90.0
    a_max: float = 30.0
    k_v: float = 4.0
    los_rate_tau: float = 0.15
    crossfade_time: float = 0.5
    max_dv_per_step: float = 1.0
    lost_frames: int = 5
    cam_period: float = 0.05
    cpa_confirm_time: float = 0.4
    cpa_rate_eps: float = 1.0
    reattack_timeout: float = 8.0
    reattack_min_time: float = 0.5
    lock_frames: int = 3
    control_dt: float = 0.02
    fx: float = 1600.0
    fy: float = 1600.0
    img_w: int = 1280
    img_h: int = 720
    kf_q_accel: float = 900.0
    kf_r_center: float = 4.0
    cue_timeout: float = 2.5
    cruise_alt: float = 0.0        # >0: в SEARCH набор высоты (SITL), м
    climb_speed: float = 8.0


@dataclass
class OwnState:
    """Своя телеметрия (MAVROS odometry + attitude)."""
    p: np.ndarray
    v: np.ndarray
    r_cam_to_ned: np.ndarray
    omega_cam_frame: np.ndarray = field(
        default_factory=lambda: np.zeros(3))


@dataclass
class LoopOutput:
    state: str
    v_sp: np.ndarray
    omega_ned: np.ndarray
    vc: float
    a_cmd: np.ndarray
    alpha: float
    event: str = ''
    range_m: float | None = None
    hit: bool = False


class GuidanceLoop:
    """Петля наведения 50 Гц поверх ядра (без ROS)."""

    def __init__(self, cfg: LoopConfig | None = None,
                 init_velocity=None) -> None:
        self.cfg = cfg or LoopConfig()
        c = self.cfg
        self.sm = StateMachine(cfg=SmConfig(
            bbox_terminal_frac=c.bbox_terminal_frac,
            final_dist=c.final_dist,
            hit_dist=c.hit_dist,
            lost_frames=c.lost_frames,
            cam_period=c.cam_period,
            cpa_confirm_time=c.cpa_confirm_time,
            cpa_rate_eps=c.cpa_rate_eps,
            reattack_timeout=c.reattack_timeout,
            reattack_min_time=c.reattack_min_time,
            dt=c.control_dt))
        self.kf = BboxKalman(q_accel=c.kf_q_accel, r_center=c.kf_r_center,
                             max_misses=c.lost_frames)
        self.centroid = CentroidTracker(c.img_w, c.img_h)
        self.crossfade = SourceCrossfade(c.crossfade_time)
        init_v = np.zeros(3) if init_velocity is None \
            else np.asarray(init_velocity, float)
        self.smoother = CommandSmoother(init_v, c.max_dv_per_step)
        self.v_sp = init_v.copy()
        self.omega = np.zeros(3)          # EMA угловой скорости ЛВ (NED)
        self.vc = 0.0                     # EMA скорости сближения
        self.range_m: float | None = None
        self.range_rate: float | None = None
        self.t_last_det: float | None = None
        self.lock_streak = 0
        self.bbox_h_frac = 0.0
        self.bbox_h_px = 0.0
        self.cue = None
        self.cue_t: float | None = None
        self.a_cmd = np.zeros(3)
        self.last_event = ''
        self._prev_state = SEARCH
        self._t_prev: float | None = None

    # ---- вспомогательное ----
    def _ray_ned(self, u_px: float, v_px: float,
                 own: OwnState) -> np.ndarray:
        c = self.cfg
        ray = np.array([(u_px - 0.5 * c.img_w) / c.fx,
                        (v_px - 0.5 * c.img_h) / c.fy, 1.0])
        ray = ray / float(np.linalg.norm(ray))
        return own.r_cam_to_ned @ ray

    def _omega_from_pixels(self, u_px, v_px, du_px, dv_px,
                           own: OwnState) -> np.ndarray:
        c = self.cfg
        return los_rate_from_pixels(
            u_px, v_px, du_px, dv_px, c.fx, c.fy,
            0.5 * c.img_w, 0.5 * c.img_h,
            own.r_cam_to_ned, own.omega_cam_frame)

    def _los_dir_ned(self, u_px: float, v_px: float,
                     own: OwnState) -> np.ndarray:
        return self._ray_ned(u_px, v_px, own)


    # ---- такт 50 Гц ----
    def update(self, t: float, own: OwnState, det=None, radar=None,
               lock_confirm: bool = False, cue=None,
               auto_lock: bool = True) -> LoopOutput:
        c = self.cfg
        dt = c.control_dt if self._t_prev is None \
            else max(1e-4, min(0.2, t - self._t_prev))
        self._t_prev = t

        # 1) камера -> трекеры; измерение — на момент съёмки кадра (det.t),
        # затем прогноз до «сейчас» (латентность канала)
        if det is not None:
            self.kf.update(det.u, det.v, det.w, det.h, det.t)
            self.kf.predict(t)
            self.centroid.update(det.u, det.v, det.w, det.h, det.t)
            self.centroid.predict(t)
            self.t_last_det = t
            self.lock_streak += 1
            # триггер TERMINAL — по измеренной высоте bbox (без фильтра:
            # у цели размер растёт как 1/r, фильтр запаздывает)
            self.bbox_h_px = float(det.h)
            self.bbox_h_frac = self.bbox_h_px / float(c.img_h)
        else:
            self.kf.predict(t)
            self.centroid.predict(t)

        # 2) радар -> дальность и Vc
        if radar is not None:
            self.range_m = float(radar.range_m)
            self.range_rate = float(radar.range_rate)
            vc_meas = -self.range_rate
            a = 1.0 - math.exp(-dt / 0.15)
            self.vc += a * (vc_meas - self.vc)

        # 3) omega ЛВ: Калман / центроид / кроссфейд
        w_kf = np.zeros(3)
        w_cent = np.zeros(3)
        u_px, v_px = 0.5 * c.img_w, 0.5 * c.img_h
        if self.kf.initialized:
            ku, kv = self.kf.center
            kdu, kdv = self.kf.velocity
            w_kf = self._omega_from_pixels(ku, kv, kdu, kdv, own)
            u_px, v_px = ku, kv
        if self.centroid.initialized:
            cu, cv = self.centroid.position
            cdu, cdv = self.centroid.velocity
            w_cent = self._omega_from_pixels(cu, cv, cdu, cdv, own)
        if self.crossfade.active:
            w_meas = self.crossfade.blend(w_kf, w_cent, t)
            if self.centroid.initialized:
                u_px, v_px = self.centroid.position
        else:
            w_meas = w_kf
        a_ema = 1.0 - math.exp(-dt / max(1e-3, c.los_rate_tau))
        self.omega += a_ema * (w_meas - self.omega)


        # 4) признаки для машины состояний
        det_age = float('inf') if self.t_last_det is None \
            else max(0.0, t - self.t_last_det)
        if cue is not None:
            self.cue = cue
            self.cue_t = t
        cue_valid = (self.cue is not None and bool(self.cue.valid)
                     and self.cue_t is not None
                     and (t - self.cue_t) <= c.cue_timeout)
        lock_ok = bool(lock_confirm) or (
            auto_lock and self.lock_streak >= c.lock_frames)
        obs = Observation(t=t, det_age=det_age,
                          bbox_h_frac=self.bbox_h_frac,
                          range_m=self.range_m,
                          range_rate=self.range_rate,
                          lock_confirm=lock_ok, cue_valid=cue_valid)
        state = self.sm.update(obs)
        self.last_event = ''
        if state != self._prev_state:
            self.last_event = f'{self._prev_state}->{state}'
            if state == TERMINAL:
                self.crossfade.start(t)
            elif state in (SEARCH, RE_ATTACK, LOST):
                self.crossfade.reset()
            if state in (RE_ATTACK, SEARCH):
                self.lock_streak = 0
            self._prev_state = state

        # 5) команда по состоянию
        v = np.asarray(own.v, float)
        speed = float(np.linalg.norm(v))
        d = v / speed if speed > 1e-3 else np.array([1.0, 0.0, 0.0])
        a_cmd = np.zeros(3)
        if state in (STRIKE, TERMINAL):
            u_ned = self._los_dir_ned(u_px, v_px, own)
            a_cmd = pn_accel_3d(c.N, self.vc, self.omega, u_ned, c.a_max)
            v_des = velocity_setpoint(v, a_cmd, c.v_cruise, c.k_v, c.v_max)
        elif state == RE_ATTACK:
            if cue_valid:
                b, e = float(self.cue.bearing), float(self.cue.elev)
                d_des = np.array([math.cos(e) * math.cos(b),
                                  math.cos(e) * math.sin(b), -math.sin(e)])
                v_des = c.v_cruise * d_des
                a_cmd = v_des - v
            else:
                v_des = self.v_sp.copy()
        else:
            # SEARCH — курс и скорость (или набор высоты в SITL);
            # FINAL/LOST — последняя команда PN
            if state == SEARCH:
                alt = -float(own.p[2])
                if c.cruise_alt > 0.0 and alt < c.cruise_alt - 1.0:
                    v_des = np.array([0.0, 0.0, -c.climb_speed])
                else:
                    v_des = c.v_cruise * d
            else:
                v_des = self.v_sp.copy()
        self.a_cmd = a_cmd
        self.v_sp = self.smoother.apply(v_des)
        return LoopOutput(state=state, v_sp=self.v_sp.copy(),
                          omega_ned=self.omega.copy(), vc=self.vc,
                          a_cmd=a_cmd, alpha=self.crossfade.alpha(t),
                          event=self.last_event, range_m=self.range_m,
                          hit=self.sm.hit)

