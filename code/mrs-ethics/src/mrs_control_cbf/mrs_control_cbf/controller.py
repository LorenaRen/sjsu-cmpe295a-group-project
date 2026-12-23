"""Go-to-goal controller for a differential-drive robot (Module 6). Pure Python.

Graph edges stay clear of walls by construction (Module 2), so the robot only has to follow straight
segments between nodes: turn on the spot towards the next node, then drive at it, steering out the
remaining heading error. Speeds are the nominal command; the CBF filter (to come) may lower them.
"""
from __future__ import annotations

import math
from typing import NamedTuple


class Pose(NamedTuple):
    x: float
    y: float
    yaw: float   # [rad], map frame


class Limits(NamedTuple):
    v_max: float = 0.25          # [m/s] cruise speed; the gate's compiler times plans with the same speed
    w_max: float = 1.0           # [rad/s]
    turn_in_place: float = 0.35  # [rad] heading error above which the robot turns without driving
    k_v: float = 0.8             # [1/s] slow down near the goal: v = k_v * distance (capped at v_max)
    k_w: float = 2.0             # [1/s] w = k_w * heading error (capped at w_max)


def wrap(angle: float) -> float:
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def go_to(pose: Pose, goal: tuple[float, float], tolerance: float,
          limits: Limits = Limits()) -> tuple[float, float, bool]:
    """(v, w, arrived) towards goal; arrived (with zero speeds) once within tolerance [m]."""
    dx, dy = goal[0] - pose.x, goal[1] - pose.y
    dist = math.hypot(dx, dy)
    if dist <= tolerance:
        return 0.0, 0.0, True
    err = wrap(math.atan2(dy, dx) - pose.yaw)
    w = max(-limits.w_max, min(limits.w_max, limits.k_w * err))
    if abs(err) > limits.turn_in_place:
        return 0.0, w, False
    v = min(limits.v_max, limits.k_v * dist) * math.cos(err)
    return max(0.0, v), w, False


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
