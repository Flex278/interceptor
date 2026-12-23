"""Тесты машины состояний: таблица переходов, гистерезис, HIT по радару."""
import unittest

from interceptor_core.state_machine import (FINAL, LOST, RE_ATTACK, SEARCH,
                                             STRIKE, TERMINAL, Observation,
                                             SmConfig, StateMachine)


class TestStateMachine(unittest.TestCase):
    def setUp(self):
        self.sm = StateMachine(cfg=SmConfig(dt=0.02))

    def step(self, t, **kw):
        return self.sm.update(Observation(t=t, **kw))

    def test_full_nominal_path(self):
        sm = self.sm
        self.assertEqual(sm.state, SEARCH)
        # без подтверждения захвата не уходим из SEARCH
        self.assertEqual(self.step(0.0, det_age=0.0, bbox_h_frac=0.01,
                                   range_m=1000.0, range_rate=-100.0,
                                   lock_confirm=False, cue_valid=True),
                         SEARCH)
        self.assertEqual(self.step(0.1, det_age=0.0, bbox_h_frac=0.01,
                                   range_m=990.0, range_rate=-100.0,
                                   lock_confirm=True, cue_valid=True), STRIKE)
        self.assertEqual(self.step(1.0, det_age=0.0, bbox_h_frac=0.36,
                                   range_m=40.0, range_rate=-110.0,
                                   lock_confirm=True, cue_valid=True),
                         TERMINAL)
        self.assertEqual(self.step(1.1, det_age=0.0, bbox_h_frac=0.5,
                                   range_m=14.0, range_rate=-110.0,
                                   lock_confirm=True, cue_valid=True), FINAL)
        self.assertEqual(self.step(1.2, det_age=0.0, bbox_h_frac=0.9,
                                   range_m=0.8, range_rate=-110.0,
                                   lock_confirm=True, cue_valid=True), FINAL)
        self.assertTrue(sm.hit)
        # после HIT состояние не меняется
        self.assertEqual(self.step(1.3, det_age=0.0, range_m=50.0,
                                   range_rate=+100.0), FINAL)
        paths = [(a, b) for _, a, b, _ in sm.log]
        self.assertEqual(paths, [(SEARCH, STRIKE), (STRIKE, TERMINAL),
                                 (TERMINAL, FINAL), (FINAL, 'HIT')])

    def test_lost_keeps_guiding_via_radar(self):
        """Потеря камеры: LOST -> FINAL по радару -> HIT (наведение не рвётся)."""
        sm = self.sm
        self.step(0.0, det_age=0.0, bbox_h_frac=0.01, range_m=200.0,
                  range_rate=-100.0, lock_confirm=True, cue_valid=True)
        self.assertEqual(sm.state, STRIKE)
        self.assertEqual(self.step(0.3, det_age=0.3, bbox_h_frac=0.01,
                                   range_m=170.0, range_rate=-100.0,
                                   lock_confirm=True, cue_valid=True), LOST)
        self.assertEqual(self.step(1.9, det_age=1.9, bbox_h_frac=0.01,
                                   range_m=14.0, range_rate=-100.0,
                                   lock_confirm=True, cue_valid=True), FINAL)
        self.step(2.0, det_age=2.0, bbox_h_frac=0.01, range_m=0.5,
                  range_rate=-100.0, lock_confirm=True, cue_valid=True)
        self.assertTrue(sm.hit)

    def test_lost_reacquire_returns_to_strike(self):
        sm = self.sm
        self.step(0.0, det_age=0.0, range_m=200.0, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        self.step(0.4, det_age=0.4, range_m=160.0, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        self.assertEqual(sm.state, LOST)
        self.assertEqual(self.step(0.5, det_age=0.0, range_m=150.0,
                                   range_rate=-100.0, lock_confirm=True,
                                   cue_valid=True), STRIKE)

    def test_cpa_leads_to_reattack_without_chatter(self):
        """После промаха RE_ATTACK держится, пока дальность растёт."""
        sm = self.sm
        self.step(0.0, det_age=0.0, range_m=100.0, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        t = 0.0
        while sm.state == STRIKE and t < 5.0:
            t += 0.02
            self.step(t, det_age=0.0, bbox_h_frac=0.01, range_m=50.0,
                      range_rate=+30.0, lock_confirm=True, cue_valid=True)
        self.assertEqual(sm.state, RE_ATTACK)
        # цель всё ещё в кадре, дальность растёт -> остаёмся в RE_ATTACK
        for _ in range(50):
            t += 0.02
            self.assertEqual(self.step(t, det_age=0.0, range_m=80.0,
                                       range_rate=+25.0, lock_confirm=True,
                                       cue_valid=True), RE_ATTACK)
        # развернулись, дальность снова падает и цель захвачена -> STRIKE
        t += 0.02
        self.assertEqual(self.step(t, det_age=0.0, range_m=79.0,
                                   range_rate=-5.0, lock_confirm=True,
                                   cue_valid=True), STRIKE)
        self.assertEqual(sm.attempts, 1)

    def test_reattack_without_cue_goes_search(self):
        sm = self.sm
        self.step(0.0, det_age=0.0, range_m=100.0, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        sm._go(0.0, RE_ATTACK, 'test')
        sm.state_t = 0.0
        self.assertEqual(self.step(1.0, det_age=1.0, range_m=120.0,
                                   range_rate=+30.0, cue_valid=False),
                         RE_ATTACK)
        self.assertEqual(self.step(8.5, det_age=8.5, range_m=400.0,
                                   range_rate=+30.0, cue_valid=False), SEARCH)

    def test_hit_requires_radar_range_below_hit_dist(self):
        sm = self.sm
        self.step(0.0, det_age=0.0, range_m=20.0, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        self.step(0.1, det_age=0.0, range_m=14.0, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        self.assertEqual(sm.state, FINAL)
        self.assertFalse(sm.hit)
        self.step(0.2, det_age=0.0, range_m=1.2, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        self.assertFalse(sm.hit)
        self.step(0.3, det_age=0.0, range_m=0.9, range_rate=-100.0,
                  lock_confirm=True, cue_valid=True)
        self.assertTrue(sm.hit)

    def test_no_hit_in_search(self):
        sm = self.sm
        self.step(0.0, det_age=0.0, range_m=0.5, range_rate=-1.0,
                  lock_confirm=False, cue_valid=False)
        self.assertFalse(sm.hit)
        self.assertEqual(sm.state, SEARCH)


if __name__ == '__main__':
    unittest.main()

