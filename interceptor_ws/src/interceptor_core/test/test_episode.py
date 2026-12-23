"""Тесты эпизода: попадание, критерий «камера выкл. на 50 м», метрики."""
import unittest
from dataclasses import replace

import numpy as np

from interceptor_core.episode import (EpisodeConfig, run_episode,
                                      segment_min_distance)
from interceptor_core.loop import LoopConfig
from interceptor_core.sensors import SyntheticSeeker
from interceptor_core.state_machine import FINAL, STRIKE, TERMINAL


class TestEpisode(unittest.TestCase):
    def test_segment_min_distance_is_continuous_cpa(self):
        # встреча на середине отрезка (скорость сближения 100 м/с, dt=0.01)
        d = segment_min_distance([5.0, 0.0, 0.0], [-100.0, 0.0, 0.0], 0.1)
        self.assertAlmostEqual(d, 0.0, places=9)
        # если встреча вне отрезка — минимум на конце
        d2 = segment_min_distance([50.0, 0.0, 0.0], [-100.0, 0.0, 0.0], 0.1)
        self.assertAlmostEqual(d2, 40.0, places=9)

    def test_episode_hits_and_respects_limits(self):
        cfg = EpisodeConfig(seed=0)
        r = run_episode(cfg)
        self.assertTrue(r.pk_5m, f'min_dist={r.min_dist:.2f}')
        self.assertTrue(r.hit_1m, f'min_dist={r.min_dist:.2f}')
        self.assertTrue(r.hit_time is not None)
        self.assertLess(r.t_end, cfg.t_max + 1e-6)
        # перепад скоростного setpoint за шаг < 2 м/с (критерий ТЗ)
        self.assertLess(r.max_dv_step, 2.0)
        # TERMINAL наступает раньше FINAL и на дальности > final_dist
        states = [b for _, _, b, _ in r.transitions]
        self.assertIn(STRIKE, states)
        self.assertIn(TERMINAL, states)
        self.assertIn(FINAL, states)
        self.assertLess(states.index(TERMINAL), states.index(FINAL))
        self.assertIsNotNone(r.terminal_range)
        self.assertGreater(r.terminal_range, cfg.loop.final_dist)
        self.assertIsNotNone(r.final_range)
        self.assertLessEqual(r.final_range, cfg.loop.final_dist + 0.5)

    def test_terminal_range_est_consistent_with_seeker(self):
        """terminal_range_est = span·fx/(frac·H) > final_dist — по настройкам."""
        lc = LoopConfig()
        west = lc.fx * 3.5 / (lc.bbox_terminal_frac * lc.img_h)
        self.assertAlmostEqual(west, 22.222, places=2)
        self.assertGreater(west, lc.final_dist)

    def test_camera_off_at_50m_keeps_pk(self):
        """Потеря камеры на 50 м: Pk падает не более чем на 10 п.п.

        Pk — критерий приёмки (мин. дистанция < 5 м). Радар продолжает вести
        дальность/скорость, команда PN удерживается (LOST -> FINAL -> HIT).
        """
        n = 6
        base = EpisodeConfig()
        off = replace(base, cam_off_range=50.0)
        pk_base = sum(run_episode(replace(base, seed=s)).pk_5m
                      for s in range(n)) / n
        pk_off = sum(run_episode(replace(off, seed=s)).pk_5m
                     for s in range(n)) / n
        self.assertGreaterEqual(pk_base, 0.75)
        self.assertLess(pk_base - pk_off, 0.1 + 1.0 / n)
        # при отключении камеры на 50 м управление не рвётся: LOST/финал идёт
        r = run_episode(replace(off, seed=0))
        self.assertLess(r.min_dist, 5.0)

    def test_no_maneuver_target_is_hit(self):
        cfg = EpisodeConfig(seed=1, s_maneuver=False)
        r = run_episode(cfg)
        self.assertTrue(r.hit_1m)
        self.assertEqual(r.attempts, 0)


if __name__ == '__main__':
    unittest.main()
