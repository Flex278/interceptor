"""Тесты сенсоров: pinhole-сикер, радар, целеуказание, terminal_range_est."""
import math
import unittest

import numpy as np

from interceptor_core.loop import LoopConfig
from interceptor_core.sensors import (GroundCueModel, RadarModel,
                                      SyntheticSeeker)


class TestSeekerGeometry(unittest.TestCase):
    def test_bbox_size_is_f_span_over_r(self):
        sk = SyntheticSeeker(fx=1600.0, fy=1600.0, img_w=1280, img_h=720,
                             target_span=3.5, dropout=0.0, sigma_px=0.0,
                             latency=0.0)
        p_i = np.zeros(3)
        p_t = np.array([100.0, 0.0, 0.0])      # строго по боресcайту
        u, v, w, h, r = sk.project(p_i, np.array([70.0, 0.0, 0.0]), 0.0, p_t)
        self.assertAlmostEqual(r, 100.0)
        self.assertAlmostEqual(u, 640.0)
        self.assertAlmostEqual(v, 360.0)
        self.assertAlmostEqual(h, 1600.0 * 3.5 / 100.0, places=6)
        self.assertAlmostEqual(w, h, places=6)

    def test_target_behind_camera_not_detected(self):
        sk = SyntheticSeeker(dropout=0.0, sigma_px=0.0, latency=0.0)
        p_i = np.zeros(3)
        p_t = np.array([-50.0, 10.0, 0.0])
        self.assertIsNone(sk.project(p_i, np.array([70.0, 0.0, 0.0]), 0.0,
                                     p_t))

    def test_terminal_range_est_above_final_dist(self):
        """Порог bbox_h/H = 0.35 достигается на ~22 м > final_dist = 15 м."""
        c = LoopConfig()
        sk = SyntheticSeeker(fx=c.fx, fy=c.fy, img_w=c.img_w, img_h=c.img_h,
                             target_span=3.5, dropout=0.0, sigma_px=0.0,
                             latency=0.0)
        r_est = sk.fy * sk.target_span / (c.bbox_terminal_frac * c.img_h)
        self.assertAlmostEqual(r_est, 1600.0 * 3.5 / (0.35 * 720), places=6)
        self.assertGreater(r_est, c.final_dist + 3.0)
        # проверка по проекции: на r_est высота bbox ровно 0.35 кадра
        p_i = np.zeros(3)
        p_t = np.array([r_est, 0.0, 0.0])
        _, _, _, h, _ = sk.project(p_i, np.array([70.0, 0.0, 0.0]), 0.0, p_t)
        self.assertAlmostEqual(h / c.img_h, c.bbox_terminal_frac, places=3)

    def test_dropout_and_latency(self):
        sk = SyntheticSeeker(dropout=1.0, sigma_px=0.0, latency=0.06,
                             rate_hz=20.0)
        p_i = np.zeros(3)
        v = np.array([70.0, 0.0, 0.0])
        p_t = np.array([200.0, 0.0, 0.0])
        dt = 0.02
        got = [sk.observe(k * dt, p_i, v, 0.0, p_t) for k in range(20)]
        self.assertTrue(all(g is None for g in got))

    def test_cam_off_range(self):
        sk = SyntheticSeeker(dropout=0.0, sigma_px=0.0, latency=0.0,
                             cam_off_range=50.0, rate_hz=20.0)
        p_i = np.zeros(3)
        v = np.array([70.0, 0.0, 0.0])
        # кадр на 60 м — камера работает
        det = sk.observe(0.0, p_i, v, 0.0, np.array([60.0, 0.0, 0.0]))
        self.assertIsNotNone(det)
        # кадр на 40 м — камера отключена по дальности
        det2 = sk.observe(0.05, p_i, v, 0.0, np.array([40.0, 0.0, 0.0]))
        self.assertIsNone(det2)
        self.assertTrue(sk.cam_off)

    def test_latency_delays_detection(self):
        sk = SyntheticSeeker(dropout=0.0, sigma_px=0.0, latency=0.1,
                             rate_hz=10.0)
        p_i = np.zeros(3)
        v = np.array([70.0, 0.0, 0.0])
        p_t = np.array([200.0, 0.0, 0.0])
        self.assertIsNone(sk.observe(0.0, p_i, v, 0.0, p_t))  # кадр в пути
        det = None
        for k in range(1, 15):
            det = sk.observe(k * 0.02, p_i, v, 0.0, p_t)
            if det is not None:
                break
        self.assertIsNotNone(det)
        self.assertAlmostEqual(det.t, 0.0, places=6)   # время съёмки кадра
        self.assertAlmostEqual(k * 0.02, 0.1, delta=0.021)

    def test_bbox_clipped_to_frame(self):
        sk = SyntheticSeeker(dropout=0.0, sigma_px=0.0, latency=0.0,
                             target_span=3.5)
        p_i = np.zeros(3)
        v = np.array([70.0, 0.0, 0.0])
        det = sk._frame(0.0, p_i, v, 0.0, np.array([40.0, 0.0, 0.0]))
        self.assertIsNotNone(det)
        self.assertLessEqual(det.h, 720.0)
        self.assertLessEqual(det.u + 0.5 * det.w, 1280.0 + 1e-9)
        self.assertLessEqual(det.v + 0.5 * det.h, 720.0 + 1e-9)


class TestRadarAndCue(unittest.TestCase):
    def test_radar_noise_and_range_rate(self):
        rd = RadarModel(sigma_range=0.5, sigma_rate=0.5, rate_hz=20.0,
                        seed=3)
        p_i = np.zeros(3)
        v_i = np.array([70.0, 0.0, 0.0])
        p_t = np.array([1000.0, 0.0, 0.0])
        v_t = np.array([0.0, 50.0, 0.0])
        s = rd.observe(0.0, p_i, v_i, p_t, v_t)
        self.assertIsNotNone(s)
        self.assertAlmostEqual(s.range_m, 1000.0, delta=2.5)
        # dr/dt = u · v_rel = -70 (цель летит вбок, перехватчик на неё)
        self.assertAlmostEqual(s.range_rate, -70.0, delta=3.0)
        # такт 20 Гц: между тактами измерения нет
        self.assertIsNone(rd.observe(0.01, p_i, v_i, p_t, v_t))
        self.assertIsNotNone(rd.observe(0.05, p_i, v_i, p_t, v_t))

    def test_ground_cue_bearing_elev(self):
        cue = GroundCueModel(rate_hz=1.0, sigma_deg=0.0, seed=1)
        c = cue.observe(0.0, np.zeros(3), np.array([1000.0, 1000.0, -600.0]))
        self.assertAlmostEqual(c.bearing, math.pi / 4, places=6)
        self.assertAlmostEqual(c.elev, math.atan2(600.0, math.hypot(1000, 1000)),
                               places=6)
        self.assertTrue(c.valid)
        self.assertIsNone(cue.observe(0.5, np.zeros(3),
                                      np.array([1000.0, 1000.0, -600.0])))


if __name__ == '__main__':
    unittest.main()
