"""What each robot perceives: WorldState.obstacles (pure Python, no ROS).

The LiDAR sees that something is there but not what it is. What it is comes from the world's
`actors` list (mrs_sim worlds/<name>.yaml), the perfect-perception assumption of the
Implementation Guide: people and obstacle boxes, each with an id, a type and a position.

A robot perceives an actor when both hold:
  - it is within `radius` (4.0 m) of the robot, centre to centre, and
  - they share a zone of the map (same room, corridor or doorway), so nothing is seen through a wall.

Each perceived actor is reported with `at`: the nearest graph node when it is within node_radius
of one, else the nearest edge as an undirected edge id ("hall_a--hall_b"). Actors stand still, so
an edge has no direction for them; the undirected form is the one blocked_edges uses.

Actors are static for now: mrs_sim's Actor has no appear / disappear times yet (Implementation
Guide, Module 3 step 4). When it gets them, filter the actor list by time before calling this.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable

from mrs_common import names as N
from mrs_sim.world_map import Actor, WorldMap

from .locate import NODE_RADIUS, dist_to_segment

PERCEPTION_RADIUS = 4.0  # [m]


@dataclass(frozen=True)
class Perceived:
    id: str
    type: str          # "person" or "obstacle" (PerceivedEntity.TYPE_*)
    at: str            # a node, or an undirected edge id
    x: float           # map frame [m]
    y: float
    distance: float    # from the robot's centre [m]


def actor_at(wm: WorldMap, x: float, y: float, node_radius: float = NODE_RADIUS) -> str:
    node, d = wm.nearest_node(x, y)
    if d <= node_radius:
        return node
    nodes = wm.nodes
    a, b = min(wm.edges, key=lambda e: (dist_to_segment(x, y, nodes[e[0]].x, nodes[e[0]].y,
                                                         nodes[e[1]].x, nodes[e[1]].y), N.edge_id(*e)))
    return N.edge_id(a, b)


class Perception:
    """Precomputes each actor's zones and `at` once; perceived_by() is then cheap."""

    def __init__(self, wm: WorldMap, actors: Iterable[Actor] | None = None, *,
                 radius: float = PERCEPTION_RADIUS, node_radius: float = NODE_RADIUS):
        if not (math.isfinite(radius) and radius > 0):
            raise ValueError(f"perception radius must be > 0 m, got {radius}")
        self.wm = wm
        self.radius = radius
        self.actors = tuple(wm.actors if actors is None else actors)
        self._zones = {a.id: frozenset(wm.zones_at(a.x, a.y)) for a in self.actors}
        self._at = {a.id: actor_at(wm, a.x, a.y, node_radius) for a in self.actors}

    def perceived_by(self, x: float, y: float) -> list[Perceived]:
        """The actors a robot at (x, y) perceives, nearest first."""
        robot_zones = frozenset(self.wm.zones_at(x, y))
        out = []
        for a in self.actors:
            d = math.hypot(a.x - x, a.y - y)
            if d <= self.radius and robot_zones & self._zones[a.id]:
                out.append(Perceived(a.id, a.type, self._at[a.id], a.x, a.y, d))
        return sorted(out, key=lambda p: (p.distance, p.id))
