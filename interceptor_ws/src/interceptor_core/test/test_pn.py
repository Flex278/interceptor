"""Тесты ядра: PN 3D, пиксели -> omega, скоростной setpoint, slew-лимит."""
import math
import unittest

import numpy as np

from interceptor_core.pn import (
    CommandSmoother,
    cam_basis,
    clamp_norm,
    closing_velocity,
    los_rate_from_pixels,
    los_rate_vector,
    ned_from_forward_right,
    pn_accel_3d,
    roll_from_quat,
    rot_from_quat,
    saturate,
    slew_limit_vec,
    velocity_setpoint,
    yaw_from_quat,
)


class TestPnCore(unittest.TestCase):
    def test_closing_velocity_sign(self):
        u = np.array([1.0, 0.0, 0.0])
        self.assertAlmostEqual(
            closing_velocity(u, np.array([-50.0, 0, 0])), 50.0)
        self.assertAlmostEqual(
            closing_velocity(u, np.array([50.0, 0, 0])), -50.0)

    def test_los_rate_vector_is_perpendicular_and_exact(self):
        u = np.array([0.6, 0.8, 0.0])
        v_rel = np.array([-70.0, 50.0, 5.0])
        r = 500.0
        om = los_rate_vector(u, v_rel, r)
        self.assertAlmostEqual(float(np.dot(om, u)), 0.0, places=12)
        u_dot = (v_rel - u * float(np.dot(u, v_rel))) / r
        np.testing.assert_allclose(np.cross(om, u), u_dot, atol=1e-12)

    def test_pn_accel_sign_kills_los_rate(self):
        """Команда PN направлена в сторону вращения ЛВ и гасит omega."""
        u = np.array([0.6, 0.8, 0.0])
        om = np.array([0.0, 0.0, 0.02])
        vc = 100.0
        a = pn_accel_3d(4.0, vc, om, u, 1000.0)
        np.testing.assert_allclose(a, 4.0 * vc * np.cross(om, u))
        self.assertGreater(float(np.dot(a, np.cross(om, u))), 0.0)

    def test_pn_accel_zero_when_opening_and_saturated(self):
        u = np.array([1.0, 0.0, 0.0])
        om = np.array([0.0, 0.0, 1.0])
        np.testing.assert_allclose(
            pn_accel_3d(4.0, -10.0, om, u, 30.0), np.zeros(3))
        a_sat = pn_accel_3d(4.0, 100.0, om, u, 30.0)
        self.assertAlmostEqual(float(np.linalg.norm(a_sat)), 30.0, places=9)

    def test_pn_closed_loop_sign_hits_target(self):
        """Замкнутый контур с истинной omega: знак +1 попадает, -1 — нет."""
        def run(sign):
            p_i = np.zeros(3)
            p_t = np.array([1000.0, 50.0, -20.0])
            v_t = np.array([0.0, 50.0, 0.0])
            v_i = 70.0 * (p_t - p_i) / np.linalg.norm(p_t - p_i)
            min_d = float('inf')
            for _ in range(2000):
                r_vec = p_t - p_i
                r = float(np.linalg.norm(r_vec))
                u = r_vec / r
                v_rel = v_t - v_i
                om = los_rate_vector(u, v_rel, r)
                a = sign * pn_accel_3d(4.0, closing_velocity(u, v_rel), om,
                                       u, 30.0)
                v_sp = velocity_setpoint(v_i, a, 70.0, 4.0, 90.0)
                a_app = clamp_norm(4.0 * (v_sp - v_i), 30.0)
                min_d = min(min_d, r)
                p_i = p_i + v_i * 0.02
                v_i = v_i + a_app * 0.02
                p_t = p_t + v_t * 0.02
            return min_d
        self.assertLess(run(+1.0), 2.0)
        self.assertGreater(run(-1.0), 50.0)

    def test_velocity_setpoint_gives_exact_accel_in_steady_state(self):
        v = np.array([70.0, 0.0, 0.0])
        a_cmd = np.array([0.0, 12.0, 0.0])
        v_sp = velocity_setpoint(v, a_cmd, 70.0, 4.0, 90.0)
        np.testing.assert_allclose(4.0 * (v_sp - v), a_cmd, atol=1e-9)
        # это НЕ a*dt: v = a/k_v
        self.assertAlmostEqual(float(np.linalg.norm(v_sp - v)), 3.0)

    def test_velocity_setpoint_speed_limit(self):
        v = np.array([70.0, 0.0, 0.0])
        v_sp = velocity_setpoint(v, np.array([0.0, 300.0, 0.0]), 70.0,
                                 4.0, 90.0)
        self.assertLessEqual(float(np.linalg.norm(v_sp)), 90.0 + 1e-9)

    def test_slew_limit_and_smoother_below_2mps(self):
        out = slew_limit_vec(np.zeros(3), np.array([30.0, 0.0, 0.0]), 1.0)
        np.testing.assert_allclose(out, np.array([1.0, 0.0, 0.0]))
        sm = CommandSmoother(np.zeros(3), 1.0)
        prev = sm.prev.copy()
        for cmd in (np.array([50.0, 0, 0]), np.array([-50.0, 0, 0]),
                    np.array([0.0, 40.0, 0])):
            cur = sm.apply(cmd)
            self.assertLess(float(np.linalg.norm(cur - prev)), 2.0)
            prev = cur

    def test_saturate_and_clamp_norm(self):
        self.assertEqual(saturate(5.0, 3.0), 3.0)
        self.assertEqual(saturate(-5.0, 3.0), -3.0)
        self.assertEqual(saturate(1.0, 3.0), 1.0)
        with self.assertRaises(ValueError):
            saturate(1.0, -1.0)
        np.testing.assert_allclose(clamp_norm([3.0, 4.0, 0.0], 2.5),
                                   np.array([1.5, 2.0, 0.0]))

    def test_cam_basis_orthonormal_and_axes(self):
        for v in ([70.0, 0.0, 0.0], [0.0, 70.0, 0.0], [40.0, 0.0, 30.0],
                  [0.0, 0.0, -20.0]):
            R = cam_basis(np.array(v))
            np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(float(np.linalg.det(R)), 1.0, places=12)
        R = cam_basis(np.array([70.0, 0.0, 0.0]))
        np.testing.assert_allclose(R[:, 2], np.array([1.0, 0.0, 0.0]))
        np.testing.assert_allclose(R[:, 0], np.array([0.0, 1.0, 0.0]))
        np.testing.assert_allclose(R[:, 1], np.array([0.0, 0.0, 1.0]))

    def test_omega_from_pixels_matches_true_los_rate(self):
        """Пиксели + гироскопы -> omega ЛВ точно (включая вращение камеры)."""
        from interceptor_core.sensors import SyntheticSeeker
        sk = SyntheticSeeker(fx=1600.0, fy=1600.0, img_w=1280, img_h=720,
                             dropout=0.0, sigma_px=0.0, latency=0.0)
        p_i = np.zeros(3)
        p_t = np.array([433.0, 250.0, -100.0])
        v_rel = np.array([-70.0, 50.0, 0.0])
        om_cam = np.array([0.05, -0.02, 0.30])   # вращается камера
        v_aim = np.array([70.0, 0.0, 0.0])
        v_t = np.array([0.0, 50.0, 0.0])         # v_rel = v_t - v_i
        u0, v0, _, _, r = sk.project(p_i, v_aim, 0.0, p_t)
        dt = 1e-4
        ang = float(np.linalg.norm(om_cam)) * dt
        ax = om_cam / float(np.linalg.norm(om_cam))
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]],
                      [-ax[1], ax[0], 0]])
        dR = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)
        R0 = cam_basis(v_aim, 0.0)
        R1 = dR @ R0
        # цель и перехватчик движутся, кадр камеры поворачивается
        los1 = (p_t + v_t * dt) - (p_i + v_aim * dt)
        los1 = los1 / float(np.linalg.norm(los1))
        lc = R1.T @ los1
        u1 = 640.0 + 1600.0 * lc[0] / lc[2]
        v1 = 360.0 + 1600.0 * lc[1] / lc[2]
        du, dv = (u1 - u0) / dt, (v1 - v0) / dt
        om_rec = los_rate_from_pixels(u0, v0, du, dv, 1600.0, 1600.0,
                                      640.0, 360.0, R0, om_cam)
        los = (p_t - p_i) / r
        om_true = los_rate_vector(los, v_rel, r)
        perp_rec = om_rec - los * float(np.dot(om_rec, los))
        perp_true = om_true - los * float(np.dot(om_true, los))
        np.testing.assert_allclose(perp_rec, perp_true, atol=3e-3)

    def test_quat_helpers(self):
        q = [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)]
        self.assertAlmostEqual(yaw_from_quat(q), math.pi / 2)
        self.assertAlmostEqual(roll_from_quat([1.0, 0.0, 0.0, 0.0]), 0.0)
        np.testing.assert_allclose(rot_from_quat([1.0, 0, 0, 0]), np.eye(3))

    def test_ned_from_forward_right(self):
        vx, vy = ned_from_forward_right(0.0, 1.0, 0.0)
        self.assertAlmostEqual(vx, 1.0)
        self.assertAlmostEqual(vy, 0.0)
        vx, vy = ned_from_forward_right(0.0, 0.0, 1.0)
        self.assertAlmostEqual(vy, 1.0)


if __name__ == '__main__':
    unittest.main()

