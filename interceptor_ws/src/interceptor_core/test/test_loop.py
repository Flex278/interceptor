"""Тесты петли GuidanceLoop: переходы автомата и анти-скачок setpoint."""
import unittest

import numpy as np

from interceptor_core.loop import GuidanceLoop, LoopConfig, OwnState
from interceptor_core.pn import cam_basis
from interceptor_core.sensors import Detection, GroundCue, RadarSample
from interceptor_core.state_machine import (FINAL, LOST, RE_ATTACK, SEARCH,
                                            STRIKE, TERMINAL)

DT = 0.02


def _own(v=(70.0, 0.0, 0.0)):
    v = np.array(v, float)
    return OwnState(p=np.zeros(3), v=v, r_cam_to_ned=cam_basis(v))


class TestGuidanceLoop(unittest.TestCase):
    def _scripted_run(self):
        """Провести петлю по всем переходам и вернуть (states, max_dv)."""
        loop = GuidanceLoop(LoopConfig(), init_velocity=[70.0, 0.0, 0.0])
        own = _own()
        prev = loop.v_sp.copy()
        info = {'max_dv': 0.0}
        # целеуказание «в сторону» — в RE_ATTACK команда реально меняется
        cue = GroundCue(t=0.0, bearing=1.2, elev=0.1)

        def tick(t, det=None, rng=800.0, rr=-100.0):
            out = loop.update(t, own, det=det,
                              radar=RadarSample(t=t, range_m=rng,
                                                range_rate=rr),
                              cue=cue)
            dv = float(np.linalg.norm(out.v_sp - prev))
            info['max_dv'] = max(info['max_dv'], dv)
            prev[:] = out.v_sp
            return out

        def small_det(t):
            return Detection(t=t, u=640.0, v=360.0, w=4.0, h=4.0)

        def big_det(t, h):
            return Detection(t=t, u=640.0, v=360.0, w=h, h=h)

        states = []
        t = 0.0
        # 1) SEARCH -> STRIKE: 3 кадра захвата
        for k in range(20):
            t = k * DT
            det = small_det(t) if k % 5 == 0 else None
            states.append(tick(t, det=det).state)
        # 2) STRIKE -> LOST: камера молчит > 5 кадров (дальность ещё 700 м)
        for k in range(20, 80):
            t = k * DT
            states.append(tick(t, rng=700.0).state)
        # 3) LOST -> STRIKE: повторный захват
        for k in range(80, 110):
            t = k * DT
            det = small_det(t) if k % 5 == 0 else None
            states.append(tick(t, det=det, rng=600.0).state)
        # 4) STRIKE -> TERMINAL: bbox_h_frac = 300/720 = 0.42 > 0.35
        for k in range(110, 150):
            t = k * DT
            det = big_det(t, 300.0) if k % 5 == 0 else None
            states.append(tick(t, det=det, rng=40.0).state)
        # 5) TERMINAL -> FINAL: дальность < 15 м
        for k in range(150, 180):
            t = k * DT
            det = big_det(t, 400.0) if k % 5 == 0 else None
            states.append(tick(t, det=det, rng=10.0).state)
        # 6) FINAL -> RE_ATTACK: CPA (дальность растёт)
        for k in range(180, 220):
            t = k * DT
            states.append(tick(t, rng=12.0 + (t - 180 * DT) * 25.0,
                               rr=+25.0).state)
        # 7) RE_ATTACK -> STRIKE: разворот к цели и повторный захват
        for k in range(220, 320):
            t = k * DT
            det = small_det(t) if k % 5 == 0 else None
            states.append(tick(t, det=det, rng=60.0, rr=-30.0).state)
        return states, info['max_dv']

    def test_all_states_visited(self):
        states, _ = self._scripted_run()
        for s in (SEARCH, STRIKE, TERMINAL, FINAL, LOST, RE_ATTACK):
            self.assertIn(s, states, f'состояние {s} не посещено')

    def test_setpoint_step_below_2mps_on_all_transitions(self):
        """Критерий ТЗ: перепад setpoint < 2 м/с за шаг на любом переходе."""
        _, max_dv = self._scripted_run()
        self.assertLess(max_dv, 2.0)
        self.assertGreater(max_dv, 0.0)

    def test_state_order_is_legal(self):
        states, _ = self._scripted_run()
        allowed = {
            SEARCH: {STRIKE},
            STRIKE: {TERMINAL, FINAL, LOST, RE_ATTACK},
            TERMINAL: {FINAL, LOST, RE_ATTACK},
            FINAL: {RE_ATTACK},
            LOST: {STRIKE, FINAL, RE_ATTACK},
            RE_ATTACK: {STRIKE, SEARCH},
        }
        for a, b in zip(states, states[1:]):
            if a != b:
                self.assertIn(b, allowed[a], f'запрещённый переход {a}->{b}')

    def test_search_climbs_to_cruise_alt(self):
        """SITL: в SEARCH борт набирает высоту до cruise_alt, затем летит."""
        cfg = LoopConfig(cruise_alt=90.0, climb_speed=8.0)
        loop = GuidanceLoop(cfg, init_velocity=[70.0, 0.0, 0.0])
        own_low = OwnState(p=np.array([0.0, 0.0, 0.0]),
                           v=np.array([70.0, 0.0, 0.0]),
                           r_cam_to_ned=cam_basis(np.array([70.0, 0.0, 0.0])))
        out = None
        for k in range(200):
            out = loop.update(k * DT, own_low,
                              radar=RadarSample(t=k * DT, range_m=1000.0,
                                                range_rate=-100.0))
        self.assertEqual(out.state, SEARCH)
        self.assertLess(out.v_sp[2], -7.5)            # вверх (NED z<0)
        self.assertLess(float(np.linalg.norm(out.v_sp[:2])), 1.5)
        own_high = OwnState(p=np.array([0.0, 0.0, -90.0]),
                            v=np.array([70.0, 0.0, 0.0]),
                            r_cam_to_ned=cam_basis(np.array([70.0, 0.0, 0.0])))
        for k in range(200, 400):
            out = loop.update(k * DT, own_high,
                              radar=RadarSample(t=k * DT, range_m=1000.0,
                                                range_rate=-100.0))
        self.assertAlmostEqual(out.v_sp[0], 70.0, delta=1.0)
        self.assertAlmostEqual(out.v_sp[2], 0.0, delta=0.5)


if __name__ == '__main__':
    unittest.main()
