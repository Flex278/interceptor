"""Юнит-тесты чистых вспомогательных функций (pytest, без ROS)."""
import math

import pytest

from interceptor_demo.intercept_utils import (
    contact_between,
    distance3,
    lock_approach_speed,
    quat_from_dir,
    wrap_pi,
)


def _rotate_x(q, v=(1.0, 0.0, 0.0)):
    """Поворот вектора кватернионом q=(x,y,z,w) (проверка геометрии)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # v' = v + 2*q_vec x (q_vec x v + qw*v)
    cx = qy * vz - qz * vy + qw * vx
    cy = qz * vx - qx * vz + qw * vy
    cz = qx * vy - qy * vx + qw * vz
    return (vx + 2.0 * (qy * cz - qz * cy),
            vy + 2.0 * (qz * cx - qx * cz),
            vz + 2.0 * (qx * cy - qy * cx))


def test_quat_from_dir_identity_and_axes():
    assert quat_from_dir(1.0, 0.0, 0.0) == (0.0, 0.0, 0.0, 1.0)
    q = quat_from_dir(0.0, 1.0, 0.0)                    # +X -> +Y: 90° по Z
    assert q == pytest.approx((0.0, 0.0, math.sin(math.pi / 4),
                               math.cos(math.pi / 4)))
    q = quat_from_dir(-1.0, 0.0, 0.0)                   # +X -> -X: 180° по Z
    assert q == pytest.approx((0.0, 0.0, 1.0, 0.0))
    assert quat_from_dir(0.0, 0.0, 0.0) == (0.0, 0.0, 0.0, 1.0)


def test_quat_from_dir_rotates_x_to_direction():
    for d in [(0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (0.3, -0.5, 0.8),
              (-0.2, 0.9, -0.4)]:
        n = math.sqrt(sum(c * c for c in d))
        q = quat_from_dir(*d)
        assert sum(c * c for c in q) == pytest.approx(1.0)
        assert _rotate_x(q) == pytest.approx(tuple(c / n for c in d), abs=1e-9)


def test_lock_approach_speed_profile():
    assert lock_approach_speed(60.0, 18.0) == pytest.approx(18.0)
    assert lock_approach_speed(18.0, 18.0) == pytest.approx(18.0)
    assert lock_approach_speed(10.0, 18.0) == pytest.approx(10.0)
    assert lock_approach_speed(6.0, 18.0) == pytest.approx(6.0)
    assert lock_approach_speed(0.0, 18.0) == 0.0
    assert lock_approach_speed(-1.0, 18.0) == 0.0
    assert lock_approach_speed(None, 18.0) == 0.0
    assert lock_approach_speed(float('nan'), 18.0) == 0.0


def test_contact_between_any_order():
    pairs = [('x500_depth_0::base_link::base_link_collision',
              'x500_1::wing_shell::target_wing_collision')]
    assert contact_between(pairs, 'x500_depth_0', 'x500_1')
    pairs_rev = [(b, a) for a, b in pairs]
    assert contact_between(pairs_rev, 'x500_depth_0', 'x500_1')


def test_contact_between_ignores_ground_and_other_models():
    pairs = [('ground_plane::link::collision', 'x500_1::base_link::c'),
             ('x500_depth_0::base_link::c', 'ground_plane::link::collision'),
             ('x500_1::base_link::c', 'x500_1::base_link::c'),
             ('x500_10::base_link::c', 'x500_depth_0::base_link::c')]
    assert not contact_between(pairs, 'x500_depth_0', 'x500_1')
    assert not contact_between([], 'x500_depth_0', 'x500_1')


def test_distance3():
    assert distance3((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) == 0.0
    assert distance3((1.0, 2.0, 3.0), (1.0, 2.0, 3.0)) == 0.0
    assert distance3((0.0, 0.0, 0.0), (1.0, 2.0, 2.0)) == pytest.approx(3.0)
    assert distance3((40.0, 60.0, 25.0), (0.0, 0.0, 20.0)) == \
        pytest.approx(math.sqrt(1600.0 + 3600.0 + 25.0))


def test_wrap_pi():
    assert wrap_pi(0.0) == pytest.approx(0.0)
    assert wrap_pi(math.pi) == pytest.approx(math.pi)
    assert wrap_pi(math.pi + 0.1) == pytest.approx(-math.pi + 0.1)
    assert wrap_pi(-math.pi - 0.1) == pytest.approx(math.pi - 0.1)
    assert wrap_pi(3.0 * math.pi / 2.0) == pytest.approx(-math.pi / 2.0)
