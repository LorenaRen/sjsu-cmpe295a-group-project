"""The whole team's world state, once per tick (pure Python, no ROS).

world_state_node.py feeds it the latest ground-truth pose and scan of every robot and calls
step(now) at the publish rate (2 Hz); each step gives one TeamTick, which the node turns into
one WorldState per robot, a TeamState and any edge events.

Stamps. A robot's WorldState is stamped with the time of its ground-truth pose, not the time it
is published: the gatekeeper rejects a plan when a robot's position is older than
team_state_max_age (1.0 s), and only the pose's own stamp says how old the position really is.
A robot whose ground truth has not arrived yet is left out of the TeamState, so the gate knows
it does not know where that robot is (fail closed), instead of being told a made-up position.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Mapping, Sequence

from mrs_sim.world_map import WorldMap

from .blocked import ACTOR_EDGE_CLEARANCE, BLOCK_AFTER, BlockedEdges, EdgeEvent, RobotTick
from .locate import NODE_RADIUS, Locator
from .perception import PERCEPTION_RADIUS, Perceived, Perception
from .sectors import BLOCKED, Sector, check_thresholds, summarize_scan

# How far ahead another robot makes a blocked front "just a robot", not a blocked edge:
# blocked distance (0.5) + the LiDAR's offset from the centre (0.15) + a robot's half length
# (0.23) + slack for the other robot's pose being one tick old.
ROBOT_IGNORE_RANGE = 1.2  # [m]


@dataclass(frozen=True)
class Settings:
    node_radius: float = NODE_RADIUS            # [m] closer than this to a node is "at" it
    sectors: int = 4                            # 4 or 8
    near: float = 1.0                           # [m] sector threshold
    blocked: float = 0.5                        # [m] sector threshold
    perception_radius: float = PERCEPTION_RADIUS  # [m]
    block_after: float = BLOCK_AFTER            # [s] sim time
    actor_edge_clearance: float = ACTOR_EDGE_CLEARANCE  # [m]
    robot_ignore_range: float = ROBOT_IGNORE_RANGE      # [m]

    def __post_init__(self):
        check_thresholds(self.sectors, self.near, self.blocked)
        for name in ("node_radius", "perception_radius", "robot_ignore_range"):
            v = getattr(self, name)
            if not (math.isfinite(v) and v > 0):
                raise ValueError(f"{name} must be > 0, got {v}")
        if not (math.isfinite(self.actor_edge_clearance) and self.actor_edge_clearance >= 0):
            raise ValueError(f"actor_edge_clearance must be >= 0, got {self.actor_edge_clearance}")


@dataclass(frozen=True)
class Pose:
    x: float      # map frame [m] (mrs_sim's ground truth is already in the map frame)
    y: float
    yaw: float    # [rad]
    stamp: float  # [s] sim time of the pose


@dataclass(frozen=True)
class Scan:
    ranges: Sequence[float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclass(frozen=True)
class RobotState:
    """Everything one WorldState carries (except episode_id, which the node adds)."""
    robot_id: str
    x: float
    y: float
    yaw: float
    at: str
    zones: tuple[str, ...]
    sectors: tuple[Sector, ...]       # empty until the robot's first scan
    obstacles: tuple[Perceived, ...]
    stamp: float                      # [s] of the pose

    def summary(self) -> dict:
        """The agent's prompt summary (the Implementation Guide's Module 3 example), without ROS.
        Same format as mrs_common.convert.world_state_to_summary on the published message."""
        return {"robot_id": self.robot_id, "at": self.at, "zones": list(self.zones),
                "sectors": {s.name: s.status for s in self.sectors},
                "perceived": [{"type": p.type, "id": p.id, "at": p.at, "distance": round(p.distance, 1)}
                              for p in self.obstacles]}


@dataclass(frozen=True)
class TeamTick:
    robots: tuple[RobotState, ...]    # robots with a pose, in robot id order
    blocked_edges: tuple[str, ...]
    events: tuple[EdgeEvent, ...] = field(default_factory=tuple)


class WorldStateBuilder:
    def __init__(self, wm: WorldMap, robot_ids: Sequence[str], settings: Settings = Settings()):
        self.wm = wm
        self.settings = settings
        self.robot_ids = tuple(sorted(robot_ids))
        self.locators = {r: Locator(wm, settings.node_radius) for r in self.robot_ids}
        self.perception = Perception(wm, radius=settings.perception_radius, node_radius=settings.node_radius)
        self.blocked = BlockedEdges(wm, block_after=settings.block_after,
                                    actor_edge_clearance=settings.actor_edge_clearance)
        self.poses: dict[str, Pose] = {}
        self.scans: dict[str, Scan] = {}

    def set_pose(self, robot_id: str, pose: Pose) -> None:
        self._known(robot_id)
        self.poses[robot_id] = pose

    def set_scan(self, robot_id: str, scan: Scan) -> None:
        self._known(robot_id)
        self.scans[robot_id] = scan

    def _known(self, robot_id: str) -> None:
        if robot_id not in self.locators:
            raise KeyError(f"unknown robot {robot_id!r}; this builder has {list(self.robot_ids)}")

    def step(self, now: float) -> TeamTick:
        s = self.settings
        robots, ticks = [], {}
        for r in self.robot_ids:
            pose = self.poses.get(r)
            if pose is None:
                continue
            at = self.locators[r].locate(pose.x, pose.y, pose.yaw)
            scan = self.scans.get(r)
            sectors = () if scan is None else tuple(summarize_scan(
                scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                sectors=s.sectors, near=s.near, blocked=s.blocked))
            robots.append(RobotState(r, pose.x, pose.y, pose.yaw, at, tuple(self.wm.zones_at(pose.x, pose.y)),
                                     sectors, tuple(self.perception.perceived_by(pose.x, pose.y, now)), pose.stamp))
            front = sectors[0] if sectors else None
            ticks[r] = RobotTick(at, front is not None and front.status == BLOCKED
                                 and not self._robot_ahead(r, pose))
        events = self.blocked.update(now, ticks)
        return TeamTick(tuple(robots), self.blocked.edges, tuple(events))

    def _robot_ahead(self, robot_id: str, pose: Pose) -> bool:
        """Another robot within robot_ignore_range, inside this robot's front sector."""
        half_width = math.pi / self.settings.sectors
        for other, p in self.poses.items():
            if other == robot_id:
                continue
            dx, dy = p.x - pose.x, p.y - pose.y
            if math.hypot(dx, dy) > self.settings.robot_ignore_range:
                continue
            bearing = math.atan2(dy, dx) - pose.yaw
            if abs(math.atan2(math.sin(bearing), math.cos(bearing))) <= half_width:
                return True
        return False


def settings_from(values: Mapping[str, object]) -> Settings:
    """Settings from node parameters (unknown keys ignored, missing keys keep their default)."""
    names = Settings.__dataclass_fields__
    return Settings(**{k: v for k, v in values.items() if k in names})
