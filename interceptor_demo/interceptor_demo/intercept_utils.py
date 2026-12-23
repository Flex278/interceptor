"""Чистые вспомогательные функции interceptor_demo (без ROS — тестируются pytest).

Состав:
  * quat_from_dir        — кватернион (x,y,z,w) поворота +X в направление;
  * lock_approach_speed  — скорость радар-подхода в LOCK: быстро на подлёте,
                           пропорционально медленнее у цели (камере нужно
                           время на захват, а не «проскок» мимо цели);
  * contact_between      — фильтр контактов Gazebo «перехватчик — цель»
                           по scoped-именам коллизий (model::link::collision);
  * distance3            — евклидова дистанция между двумя точками;
  * wrap_pi              — нормализация угла в (-pi, pi].

Единицы: метры, м/с, радианы.
"""
from __future__ import annotations

import math
from typing import Iterable

__all__ = [
    'contact_between',
    'distance3',
    'lock_approach_speed',
    'quat_from_dir',
    'wrap_pi',
]


def quat_from_dir(dx: float, dy: float, dz: float) -> tuple[float, float, float, float]:
    """Кватернион (x, y, z, w) кратчайшего поворота +X в направление (dx,dy,dz)."""
    n = math.sqrt(dx * dx + dy * dy + dz * dz)
    if n < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    ux, uy, uz = dx / n, dy / n, dz / n
    s = math.sqrt(max(0.0, uy * uy + uz * uz))     # |x_hat x u|
    if s < 1e-9:
        return (0.0, 0.0, 0.0, 1.0) if ux > 0.0 else (0.0, 0.0, 1.0, 0.0)
    half = 0.5 * math.atan2(s, ux)
    return (0.0, -uz / s * math.sin(half), uy / s * math.sin(half),
            math.cos(half))


def lock_approach_speed(range_m: float | None, v_approach: float) -> float:
    """Скорость радар-подхода в LOCK: min(дальность, v_approach).

    На подлёте (r > v_approach) — полный ход, у цели — пропорциональное
    торможение (на 10 м -> 10 м/с, на 6 м -> 6 м/с): камере нужны ~0.5 с
    (lock_frames кадров), чтобы взять цель, а не проскочить её на 18 м/с.
    """
    if range_m is None or not math.isfinite(range_m):
        return 0.0
    return max(0.0, min(float(v_approach), float(range_m)))


def contact_between(pairs: Iterable[tuple[str, str]], a_prefix: str,
                    b_prefix: str) -> bool:
    """True, если среди контактов есть пара «модель a — модель b».

    pairs — пары scoped-имён коллизий Gazebo (`<model>::<link>::<collision>`,
    как в gz.msgs.Contacts): имя модели — первый сегмент до '::'. Порядок
    коллизий в контакте произволен, учитываются оба варианта. Контакты с
    землёй и прочими моделями игнорируются.
    """
    for n1, n2 in pairs:
        m1 = n1.split('::', 1)[0]
        m2 = n2.split('::', 1)[0]
        if (m1 == a_prefix and m2 == b_prefix) or \
                (m1 == b_prefix and m2 == a_prefix):
            return True
    return False


def distance3(a: tuple[float, float, float],
              b: tuple[float, float, float]) -> float:
    """Евклидова дистанция между точками a и b (м)."""
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 +
                     (a[2] - b[2]) ** 2)


def wrap_pi(angle: float) -> float:
    """Нормализация угла в (-pi, pi] (рад)."""
    return math.atan2(math.sin(angle), math.cos(angle))
