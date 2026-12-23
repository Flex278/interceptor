"""Машина состояний перехвата (6 состояний) — чистая логика без ROS.

Состояния: SEARCH -> STRIKE -> TERMINAL -> FINAL -> (HIT | RE_ATTACK);
LOST — потеря захвата в STRIKE/TERMINAL (наведение продолжается по радару).
RE_ATTACK -> STRIKE (повторный захват) | SEARCH (цели нет по целеуказанию).

Вход — только измеряемые величины (без GT): возраст последней детекции,
доля высоты кадра, дальность/скорость дальности радара, подтверждение
захвата оператором, признак наличия наземного целеуказания.
Выход — новое состояние; все переходы пишутся в журнал (t, из, в, причина).
"""
from __future__ import annotations

from dataclasses import dataclass, field

__all__ = ['SEARCH', 'STRIKE', 'TERMINAL', 'FINAL', 'RE_ATTACK', 'LOST',
           'STATES', 'ACTIVE_STATES', 'SmConfig', 'Observation',
           'StateMachine']

SEARCH = 'SEARCH'
STRIKE = 'STRIKE'
TERMINAL = 'TERMINAL'
FINAL = 'FINAL'
RE_ATTACK = 'RE_ATTACK'
LOST = 'LOST'

STATES = (SEARCH, STRIKE, TERMINAL, FINAL, RE_ATTACK, LOST)
ACTIVE_STATES = (STRIKE, TERMINAL, FINAL, LOST)


@dataclass
class SmConfig:
    bbox_terminal_frac: float = 0.35
    final_dist: float = 15.0
    hit_dist: float = 1.0
    lost_frames: int = 5
    cam_period: float = 0.05          # 20 Гц камера
    cpa_confirm_time: float = 0.4
    cpa_rate_eps: float = 1.0         # м/с: рост дальности = промах
    reattack_timeout: float = 8.0
    reattack_min_time: float = 0.5    # минимальное время разворота до захвата
    dt: float = 0.02                  # шаг вызова update (50 Гц)


@dataclass
class Observation:
    t: float
    det_age: float = float('inf')     # с с последней детекции (inf — не было)
    bbox_h_frac: float = 0.0          # высота bbox / высота кадра
    range_m: float | None = None
    range_rate: float | None = None   # м/с, >0 — дальность растёт
    lock_confirm: bool = False        # подтверждение захвата оператором
    cue_valid: bool = False           # есть наземное целеуказание


@dataclass
class StateMachine:
    cfg: SmConfig = field(default_factory=SmConfig)
    state: str = SEARCH
    hit: bool = False
    attempts: int = 0
    state_t: float = 0.0
    cpa_accum: float = 0.0
    log: list = field(default_factory=list)
    _det_age: float = float('inf')

    def _go(self, t: float, new: str, reason: str) -> None:
        if new == self.state:
            return
        self.log.append((float(t), self.state, new, reason))
        self.state = new
        self.state_t = float(t)
        self.cpa_accum = 0.0

    @property
    def detected(self) -> bool:
        return self._det_age <= self.cfg.cam_period * self.cfg.lost_frames

    def reset(self, state: str = SEARCH) -> None:
        self.state = state
        self.hit = False
        self.attempts = 0
        self.state_t = 0.0
        self.cpa_accum = 0.0

    def _cpa(self, obs: Observation) -> bool:
        """CPA (промах): дальность устойчиво растёт cpa_confirm_time подряд."""
        rr = obs.range_rate
        if rr is None:
            self.cpa_accum = 0.0
            return False
        if rr > self.cfg.cpa_rate_eps:
            self.cpa_accum += self.cfg.dt
        else:
            self.cpa_accum = 0.0
        return self.cpa_accum >= self.cfg.cpa_confirm_time

    def update(self, obs: Observation) -> str:
        """Один такт (50 Гц). Возвращает новое состояние."""
        self._det_age = float(obs.det_age)
        if self.hit:
            return self.state
        r = obs.range_m
        detected = self.detected
        cpa = self._cpa(obs)

        # --- попадание: радар показывает дистанцию < hit_dist ---
        if self.state in ACTIVE_STATES and r is not None \
                and r <= self.cfg.hit_dist:
            self.hit = True
            self.log.append((float(obs.t), self.state, 'HIT',
                             f'range {r:.2f} <= {self.cfg.hit_dist}'))
            return self.state

        st = self.state
        if st == SEARCH:
            if obs.lock_confirm and detected:
                self._go(obs.t, STRIKE, 'lock confirmed + detection')
        elif st == STRIKE:
            if cpa:
                self.attempts += 1
                self._go(obs.t, RE_ATTACK, 'CPA without contact')
            elif not detected:
                self._go(obs.t, LOST,
                         f'no detection > {self.cfg.lost_frames} frames')
            elif r is not None and r <= self.cfg.final_dist:
                self._go(obs.t, FINAL,
                         f'range {r:.1f} <= {self.cfg.final_dist}')
            elif obs.bbox_h_frac > self.cfg.bbox_terminal_frac:
                self._go(obs.t, TERMINAL,
                         f'bbox_h_frac {obs.bbox_h_frac:.2f} > '
                         f'{self.cfg.bbox_terminal_frac}')
        elif st == TERMINAL:
            if cpa:
                self.attempts += 1
                self._go(obs.t, RE_ATTACK, 'CPA without contact')
            elif not detected:
                self._go(obs.t, LOST,
                         f'no detection > {self.cfg.lost_frames} frames')
            elif r is not None and r <= self.cfg.final_dist:
                self._go(obs.t, FINAL,
                         f'range {r:.1f} <= {self.cfg.final_dist}')
        elif st == FINAL:
            if cpa:
                self.attempts += 1
                self._go(obs.t, RE_ATTACK, 'CPA without contact')
        elif st == LOST:
            # Радар продолжает вести: наведение не ломается от потери камеры.
            if detected:
                self._go(obs.t, STRIKE, 're-acquired after ROI expand')
            elif r is not None and r <= self.cfg.final_dist:
                self._go(obs.t, FINAL,
                         f'range {r:.1f} <= {self.cfg.final_dist} (radar-only)')
            elif cpa:
                self.attempts += 1
                self._go(obs.t, RE_ATTACK, 'CPA without contact (lost)')
        elif st == RE_ATTACK:
            closing = (obs.range_rate is not None
                       and obs.range_rate < -self.cfg.cpa_rate_eps)
            if detected and obs.lock_confirm and closing \
                    and obs.t - self.state_t >= self.cfg.reattack_min_time:
                self._go(obs.t, STRIKE, 're-attack lock')
            elif not obs.cue_valid \
                    and obs.t - self.state_t >= self.cfg.reattack_timeout:
                self._go(obs.t, SEARCH, 'no cue -> SEARCH')
        return self.state

