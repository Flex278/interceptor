"""Юнит-тесты чистой математики наведения (pytest, без ROS)."""
import math

import pytest

from interceptor_demo.pn_math import (
    BboxKalman4,
    accel_to_lat_vel,
    clamp_norm,
    collision_course_velocity,
    los_rate_from_px,
    ned_from_forward_right,
    pn_accel,
    rate_limit_step,
    roll_compensate_px,
    saturate,
    yaw_from_quat,
)

DT = 0.033  # ~30 Гц


def test_kalman_tracks_constant_velocity():
    kf = BboxKalman4()
    # 3 px за ШАГ (кадр DT) -> непрерывная скорость 3/DT px/с (~91 px/с).
    for i in range(1, 60):
        kf.step(100.0 + 3.0 * i, 50.0, DT)
    du, dv = kf.pixel_velocity
    assert abs(du - 3.0 / DT) < 0.5 / DT
    assert abs(dv) < 0.5 / DT


def test_kalman_smooths_jitter():
    kf = BboxKalman4()
    truth = [100.0 + 2.0 * i for i in range(1, 80)]   # 2 px/шаг = 2/DT px/с
    last_err = None
    for i, u_true in enumerate(truth):
        noisy = u_true + (3.0 if i % 2 else -3.0)   # дрожание ±3 px
        u, v, du, dv = kf.step(noisy, 10.0, DT)
        last_err = abs(u - u_true)
    assert last_err < 3.0
    assert abs(du - 2.0 / DT) < 0.6 / DT


def test_kalman_reset_clears_state():
    kf = BboxKalman4()
    for i in range(1, 30):
        kf.step(500.0 + i, 100.0, DT)
    kf.reset()
    u, v, du, dv = kf.step(42.0, 7.0, DT)
    assert (u, v) == pytest.approx((42.0, 7.0))
    assert (du, dv) == (0.0, 0.0)


def test_los_rate_units():
    assert los_rate_from_px(10.0, 465.74) == pytest.approx(10.0 / 465.74)
    with pytest.raises(ValueError):
        los_rate_from_px(1.0, 0.0)


def test_pn_accel_sign_and_scale():
    assert pn_accel(4.0, 10.0, 0.1) == pytest.approx(4.0)
    assert pn_accel(4.0, 10.0, -0.1) == pytest.approx(-4.0)
    assert pn_accel(4.0, 0.0, 0.5) == pytest.approx(0.0)
    assert pn_accel(0.0, 15.0, 0.3) == pytest.approx(0.0)


def test_accel_to_lat_vel_is_not_integration():
    # Ключевой критерий петли: v = a/k_v, НЕ a*dt.
    assert accel_to_lat_vel(5.0, 2.5) == pytest.approx(2.0)
    with pytest.raises(ValueError):
        accel_to_lat_vel(1.0, 0.0)


def test_roll_compensate_identity_at_zero():
    assert roll_compensate_px(3.0, -2.0, 0.0) == (3.0, -2.0)


def test_roll_compensate_rotates_quarter_turn():
    du_c, dv_c = roll_compensate_px(1.0, 0.0, math.pi / 2)
    assert du_c == pytest.approx(0.0, abs=1e-9)
    assert dv_c == pytest.approx(-1.0, abs=1e-9)


def test_yaw_from_quat_cardinal():
    q = [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)]
    assert yaw_from_quat(q) == pytest.approx(math.pi / 2)


def test_ned_forward_right_geometry():
    # Курс на север: вперёд = (N, 0), вправо = восток (0, E).
    assert ned_from_forward_right(0.0, 1.0, 0.0) == (pytest.approx(1.0),
                                                     pytest.approx(0.0))
    vx, vy = ned_from_forward_right(0.0, 0.0, 1.0)
    assert vx == pytest.approx(0.0)
    assert vy == pytest.approx(1.0)
    # Курс на восток: вперёд = (0, E).
    vx, vy = ned_from_forward_right(math.pi / 2, 1.0, 0.0)
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy == pytest.approx(1.0)


def test_saturate():
    assert saturate(5.0, 3.0) == 3.0
    assert saturate(-5.0, 3.0) == -3.0
    assert saturate(1.0, 3.0) == 1.0
    with pytest.raises(ValueError):
        saturate(1.0, -1.0)


def test_rate_limit_step():
    assert rate_limit_step(1.0, 5.0, 2.0) == 3.0
    assert rate_limit_step(1.0, 5.0, 10.0) == 5.0
    assert rate_limit_step(1.0, -5.0, 2.0) == -1.0
    with pytest.raises(ValueError):
        rate_limit_step(1.0, 2.0, -1.0)


def test_clamp_norm():
    assert clamp_norm(3.0, 4.0, 10.0) == (3.0, 4.0)
    vx, vy = clamp_norm(6.0, 8.0, 5.0)          # 10 -> 5, направление то же
    assert (vx, vy) == (pytest.approx(3.0), pytest.approx(4.0))
    assert clamp_norm(0.0, 0.0, 5.0) == (0.0, 0.0)
    with pytest.raises(ValueError):
        clamp_norm(1.0, 1.0, -1.0)


def test_collision_course_head_on():
    # Цель прямо по курсу (az=0) и уходит: своя 10, сближение 2 -> v_ц=8.
    vx, vy = collision_course_velocity(10.0, 0.0, 0.0, 0.0, 20.0, 2.0,
                                       0.0, 4.0, 22.0)
    assert vx == pytest.approx(12.0)
    assert vy == pytest.approx(0.0)


def test_collision_course_crossing_target():
    # Цель в 10 м севернее и летит на восток 8 м/с: az=0, az_rate = 8/10.
    # Команда = скорость цели (0, 8) + сближение 4 м/с на север -> (4, 8).
    vx, vy = collision_course_velocity(0.0, 0.0, 0.0, 0.0, 10.0, 0.0,
                                       0.8, 4.0, 22.0)
    assert vx == pytest.approx(4.0)
    assert vy == pytest.approx(8.0)


def test_collision_course_respects_speed_budget():
    vx, vy = collision_course_velocity(0.0, 0.0, 0.0, 0.0, 5.0, -15.0,
                                       6.0, 4.0, 16.0)
    assert math.hypot(vx, vy) == pytest.approx(16.0)


def test_collision_course_hits_with_speed_loop_lag():
    """Идеальный контур с лагом скорости PX4 (τ=0.3 с): промах < 0.3 м."""
    dt, tau, close, v_lim = 0.033, 0.3, 4.0, 16.0
    tgt_p, tgt_v = [0.0, 60.0], [8.0, 8.0]      # цель 11.3 м/с, пересечение
    self_p, self_v = [0.0, 0.0], [0.0, 0.0]
    az_rate, vc, prev_az, r_prev = 0.0, 0.0, None, None
    min_r = float('inf')
    for _ in range(1500):
        dn, de = tgt_p[0] - self_p[0], tgt_p[1] - self_p[1]
        rng = math.hypot(dn, de)
        az = math.atan2(de, dn)
        if prev_az is not None:
            d = (az - prev_az + math.pi) % (2.0 * math.pi) - math.pi
            az_rate += 0.21 * (d / dt - az_rate)        # EMA ang_rate_tau 0.12
            vc += 0.1 * (-(rng - r_prev) / dt - vc)     # EMA v_closing_tau 0.3
        prev_az, r_prev = az, rng
        vn, ve = collision_course_velocity(self_v[0], self_v[1], az, 0.0,
                                           rng, vc, az_rate, close, v_lim)
        self_v[0] += dt / tau * (vn - self_v[0])         # лаг контура скорости
        self_v[1] += dt / tau * (ve - self_v[1])
        self_p[0] += self_v[0] * dt
        self_p[1] += self_v[1] * dt
        tgt_p[0] += tgt_v[0] * dt
        tgt_p[1] += tgt_v[1] * dt
        min_r = min(min_r, math.hypot(tgt_p[0] - self_p[0],
                                      tgt_p[1] - self_p[1]))
    assert min_r < 0.3
