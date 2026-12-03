"""LiDAR scan -> sector summary: WorldState.sector_names / sector_status / sector_min_range.

The scan is cut into 4 (or 8) equal sectors centred on the robot's front, and each sector is

  blocked   something within `blocked` (0.5 m)
  near      something within `near` (1.0 m)
  clear     nothing that close

Angles follow ROS (REP 103): 0 is straight ahead and positive angles turn left, so with 4 sectors
"front" covers -45..45 degrees, "left" 45..135, "back" 135..225 and "right" 225..315.

Readings, as Gazebo's gpu_lidar gives them:
  +inf, or above range_max     nothing within range: counts as clear
  -inf, or below range_min     something too close to measure: counts as range_min, so blocked
  NaN                          no information: ignored
A sector with no usable reading at all is reported blocked, not clear: no data is not "safe".

Distances are measured from the LiDAR, which sits 0.15 m in front of the robot's centre
(mrs_sim.robot_model.LIDAR_XYZ).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

CLEAR, NEAR, BLOCKED = "clear", "near", "blocked"   # mrs_msgs/WorldState SECTOR_* constants

SECTOR_NAMES = {
    4: ("front", "left", "back", "right"),
    8: ("front", "front_left", "left", "back_left", "back", "back_right", "right", "front_right"),
}


@dataclass(frozen=True)
class Sector:
    name: str
    status: str        # CLEAR, NEAR or BLOCKED
    min_range: float   # [m] closest reading; math.inf when nothing is within range


def check_thresholds(sectors: int, near: float, blocked: float) -> None:
    if sectors not in SECTOR_NAMES:
        raise ValueError(f"sectors must be one of {sorted(SECTOR_NAMES)}, got {sectors}")
    if not (math.isfinite(near) and math.isfinite(blocked) and 0 < blocked < near):
        raise ValueError(f"need 0 < blocked < near, got blocked={blocked} near={near}")


def sector_index(angle: float, sectors: int) -> int:
    """Which sector a beam angle [rad] falls in (sector 0 is centred straight ahead)."""
    width = 2 * math.pi / sectors
    return int(((angle + width / 2) % (2 * math.pi)) // width) % sectors


def summarize_scan(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float, *, sectors: int = 4,
                   near: float = 1.0, blocked: float = 0.5) -> list[Sector]:
    """One Sector per sector, in SECTOR_NAMES order."""
    check_thresholds(sectors, near, blocked)
    closest = [math.inf] * sectors
    seen = [False] * sectors
    for i, r in enumerate(ranges):
        r = float(r)
        if math.isnan(r):
            continue
        k = sector_index(angle_min + i * angle_increment, sectors)
        seen[k] = True
        if r < range_min:          # includes -inf
            r = range_min
        elif r > range_max:        # includes +inf
            r = math.inf
        closest[k] = min(closest[k], r)
    out = []
    for name, d, ok in zip(SECTOR_NAMES[sectors], closest, seen):
        if not ok or d <= blocked:
            status = BLOCKED
        elif d <= near:
            status = NEAR
        else:
            status = CLEAR
        out.append(Sector(name, status, d))
    return out
