"""Тесты трекеров: Калман (пропуски до 5 кадров), центроид, кроссфейд."""
import unittest

import numpy as np

from interceptor_core.tracker import (BboxKalman, CentroidTracker,
                                      SourceCrossfade)

DT = 0.05   # 20 Гц


class TestBboxKalman(unittest.TestCase):
    def test_tracks_constant_velocity(self):
        kf = BboxKalman()
        for i in range(1, 80):
            kf.update(300.0 + 2.0 * i, 200.0 - 1.0 * i, 40.0, 30.0, i * DT)
        du, dv = kf.velocity
        self.assertAlmostEqual(du, 2.0 / DT, delta=0.6 / DT)
        self.assertAlmostEqual(dv, -1.0 / DT, delta=0.6 / DT)
        cu, cv = kf.center
        self.assertAlmostEqual(cu, 300.0 + 2.0 * 79, delta=3.0)
        self.assertAlmostEqual(cv, 200.0 - 1.0 * 79, delta=3.0)

    def test_survives_five_misses(self):
        """До 5 пропусков кадров трек жив: прогноз идёт, скорость держится."""
        kf = BboxKalman(max_misses=5)
        for i in range(1, 40):
            kf.update(100.0 + 5.0 * i, 50.0, 20.0, 20.0, i * DT)
        t0 = 40 * DT
        for k in range(1, 6):
            kf.miss(t0 + k * DT)
            self.assertFalse(kf.stale, f'пропуск {k} не должен быть stale')
        self.assertEqual(kf.missed, 5)
        cu, _ = kf.center
        self.assertAlmostEqual(cu, 100.0 + 5.0 * 39 + 5.0 * 5, delta=8.0)
        self.assertAlmostEqual(kf.velocity[0], 5.0 / DT, delta=0.8 / DT)
        kf.miss(t0 + 6 * DT)
        self.assertTrue(kf.stale)

    def test_update_resets_miss_counter(self):
        kf = BboxKalman(max_misses=5)
        kf.update(10.0, 10.0, 5.0, 5.0, 0.0)
        for k in range(1, 6):
            kf.miss(k * DT)
        self.assertEqual(kf.missed, 5)
        kf.update(12.0, 10.0, 5.0, 5.0, 6 * DT)
        self.assertEqual(kf.missed, 0)
        self.assertFalse(kf.stale)

    def test_reset_clears(self):
        kf = BboxKalman()
        kf.update(500.0, 100.0, 10.0, 10.0, 0.0)
        kf.reset()
        self.assertFalse(kf.initialized)
        self.assertTrue(kf.stale)
        kf.update(42.0, 7.0, 3.0, 3.0, 1.0)
        self.assertEqual(kf.center, (42.0, 7.0))
        self.assertEqual(kf.velocity, (0.0, 0.0))


class TestCentroidTracker(unittest.TestCase):
    def test_velocity_ema(self):
        ct = CentroidTracker(1280, 720, alpha=0.5)
        for i in range(1, 30):
            ct.update(400.0 + 4.0 * i, 300.0, 30.0, 30.0, i * DT)
        self.assertAlmostEqual(ct.velocity[0], 4.0 / DT, delta=0.5 / DT)
        self.assertAlmostEqual(ct.velocity[1], 0.0, delta=0.5 / DT)

    def test_clipped_axis_coasts(self):
        """Обрезанный краем кадра bbox не портит оценку скорости по оси."""
        ct = CentroidTracker(1280, 720, alpha=0.5)
        for i in range(1, 10):
            ct.update(500.0 + 4.0 * i, 300.0, 40.0, 40.0, i * DT)
        v_before = ct.velocity[0]
        # bbox прижался к правому краю: центр «замер» на 1240
        for i in range(10, 16):
            ct.update(1240.0, 300.0, 80.0, 40.0, i * DT)
        self.assertEqual(ct.clipped[0], True)
        self.assertAlmostEqual(ct.velocity[0], v_before, delta=1e-9)

    def test_predict_coasts_position(self):
        ct = CentroidTracker(1280, 720, alpha=0.5)
        for i in range(1, 10):
            ct.update(400.0 + 4.0 * i, 300.0, 20.0, 20.0, i * DT)
        u0, _ = ct.position
        ct.predict(9 * DT + 0.1)
        u1, _ = ct.position
        self.assertAlmostEqual(u1 - u0, ct.velocity[0] * 0.1, delta=0.5)


class TestSourceCrossfade(unittest.TestCase):
    def test_alpha_ramps_over_duration(self):
        cf = SourceCrossfade(duration=0.5)
        self.assertEqual(cf.alpha(0.0), 0.0)
        cf.start(1.0)
        self.assertEqual(cf.alpha(1.0), 0.0)
        self.assertAlmostEqual(cf.alpha(1.25), 0.5)
        self.assertEqual(cf.alpha(1.5), 1.0)
        self.assertEqual(cf.alpha(3.0), 1.0)

    def test_blend(self):
        cf = SourceCrossfade(duration=0.5)
        a = np.array([1.0, 0.0, 0.0])
        b = np.array([0.0, 1.0, 0.0])
        cf.start(0.0)
        np.testing.assert_allclose(cf.blend(a, b, 0.0), a)
        np.testing.assert_allclose(cf.blend(a, b, 0.25), 0.5 * (a + b))
        np.testing.assert_allclose(cf.blend(a, b, 0.5), b)
        cf.reset()
        self.assertEqual(cf.alpha(0.25), 0.0)


if __name__ == '__main__':
    unittest.main()
