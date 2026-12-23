"""Общие преобразования кадров для симуляторных нод (без ROS-зависимостей).

Мир Gazebo и MAVROS используют ENU (x=East, y=North, z=Up), ядро и
px4_msgs — NED (x=North, y=East, z=Down). Здесь только пересчёт осей.
"""
from __future__ import annotations

__all__ = ['enu_to_ned', 'ned_to_enu', 'enu_vel_to_ned', 'ned_vel_to_enu']


def enu_to_ned(p):
    """Точка ENU -> NED (перестановка осей, без переноса начала)."""
    return (float(p[1]), float(p[0]), -float(p[2]))


def ned_to_enu(p):
    """Точка NED -> ENU."""
    return (float(p[1]), float(p[0]), -float(p[2]))


def enu_vel_to_ned(v):
    """Вектор скорости ENU -> NED."""
    return (float(v[1]), float(v[0]), -float(v[2]))


def ned_vel_to_enu(v):
    """Вектор скорости NED -> ENU."""
    return (float(v[1]), float(v[0]), -float(v[2]))
