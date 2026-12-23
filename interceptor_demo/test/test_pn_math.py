"""Юнит-тесты чистой математики наведения (pytest, без ROS)."""
import math

import pytest

from interceptor_demo.pn_math import (
    BboxKalman4,
    accel_to_lat_vel,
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
