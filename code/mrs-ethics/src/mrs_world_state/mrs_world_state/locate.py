"""Where a robot is on the waypoint graph: WorldState.at (pure Python, no ROS).

  at a node    the nearest graph node within node_radius (0.5 m), e.g. "room_w"
  on an edge   otherwise the nearest edge, in the direction of travel, e.g. "room_w->aisle_w"

The direction comes from the last node the robot was at: a robot that left room_w and is now
between room_w and aisle_w is on "room_w->aisle_w". When the robot has not been at either end
of the nearest edge (it started between nodes, or left the graph and came back elsewhere), the
direction comes from its heading instead.

Known limit: a robot that turns round in the middle of an edge is still reported in its first
direction until it reaches a node. The waypoint controller (Module 6) drives edges end to end,
so this should not happen in normal runs.

The gatekeeper reads `at` (mrs_ethical_gate/starts.py): a node is where the robot's plan starts;
"a->b" means it first finishes the edge and its plan starts at b. So the direction matters.
"""
from __future__ import annotations

import math
from typing import Optional

from mrs_common import names as N
from mrs_sim.world_map import WorldMap

NODE_RADIUS = 0.5  # [m] the Implementation Guide's "nearest node within 0.5 m"


def dist_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    """Distance from point p to the segment a-b."""
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


class Locator:
    """Tracks one robot. Call locate() with every new pose, in time order."""

    def __init__(self, wm: WorldMap, node_radius: float = NODE_RADIUS):
        if not (math.isfinite(node_radius) and node_radius > 0):
            raise ValueError(f"node_radius must be > 0 m, got {node_radius}")
        self.wm = wm
        self.node_radius = node_radius
        self.last_node: Optional[str] = None

    def locate(self, x: float, y: float, yaw: float) -> str:
        node, d = self.wm.nearest_node(x, y)
        if d <= self.node_radius:
            self.last_node = node
            return node
        a, b = self._nearest_edge(x, y)
        if self.last_node == b or (self.last_node != a and not self._heading_along(a, b, yaw)):
            a, b = b, a
        return f"{a}{N.TRAVEL_SEP}{b}"

    def _nearest_edge(self, x: float, y: float) -> tuple[str, str]:
        nodes = self.wm.nodes

        def key(edge: tuple[str, str]) -> tuple[float, str]:
            a, b = edge
            # Ties (e.g. exactly between two edges) go to the edge id, so the answer is deterministic.
            return dist_to_segment(x, y, nodes[a].x, nodes[a].y, nodes[b].x, nodes[b].y), N.edge_id(a, b)

        return min(self.wm.edges, key=key)

    def _heading_along(self, a: str, b: str, yaw: float) -> bool:
        """True when the robot faces from a towards b (or exactly across the edge)."""
        pa, pb = self.wm.nodes[a], self.wm.nodes[b]
        return math.cos(yaw) * (pb.x - pa.x) + math.sin(yaw) * (pb.y - pa.y) >= 0.0
