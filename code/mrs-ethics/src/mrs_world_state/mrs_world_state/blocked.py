"""Which graph edges are blocked: TeamState.blocked_edges, and the events when that changes.

An edge is blocked (both ways; ids from mrs_common.names.edge_id, e.g. "aisle_mid--aisle_w") when:

  actor   an actor stands on it while it is there (Actor.present: from `appear` to `disappear`):
          closer to the edge than the actor's radius plus actor_edge_clearance (0.20 m, half a
          robot's width). This is the inverse of mrs_sim's world test, which keeps the worlds'
          actors that far from every edge so robots can pass them; so in the shipped worlds no
          actor blocks an edge, and a scenario that wants one puts it there (actors_file).
  lidar   a robot driving the edge has seen its front sector `blocked` for block_after (3 s of
          sim time) in a row, and the thing in front of it is not another robot (the caller
          decides that: state.py leaves out robots within robot_ignore_range ahead). Another
          robot is a right-of-way problem for the planner and the CBF, not a blocked corridor.

Clearing (Implementation Guide, Module 3: "clear it when the obstacle is removed"):
  - an actor block is cleared when the actor disappears. A lidar block on the same edge is cleared
    with it: the actor was what the LiDAR saw. A robot waiting on that edge starts its 3 s afresh,
    so the scan of the tick the actor goes (taken while it was still there) blocks nothing.
  - any other lidar block is cleared when a robot drives the whole edge: it is on "a->b" and then
    at b. A robot that only gets near the obstacle and turns back does not clear it.

update() returns an EdgeEvent for every change, for /mrs/episode_event (edge_blocked /
edge_cleared). The executor (Module 6) reroutes on blocked edges and the planner (Module 4) gets
them as avoid_edge constraints; the gate leaves them out of every route.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable, Mapping, Optional

from mrs_common import names as N
from mrs_sim.actor_model import ACTOR_RADIUS
from mrs_sim.world_map import Actor, WorldMap

from .locate import dist_to_segment

EDGE_BLOCKED, EDGE_CLEARED = "edge_blocked", "edge_cleared"   # EpisodeEvent KIND_*
ACTOR, LIDAR = "actor", "lidar"

BLOCK_AFTER = 3.0             # [s] sim time the front must stay blocked
ACTOR_EDGE_CLEARANCE = 0.20   # [m] same as mrs_sim's ACTOR_EDGE_CLEARANCE in test_worlds.py (robot half width)


@dataclass(frozen=True)
class EdgeEvent:
    kind: str                       # EDGE_BLOCKED or EDGE_CLEARED
    edge: str                       # undirected edge id
    cause: str                      # ACTOR or LIDAR
    robot_id: str = ""              # the robot that saw it ("" for an actor block)
    detail: dict = field(default_factory=dict)


@dataclass(frozen=True)
class RobotTick:
    """What the tracker needs about one robot at one tick."""
    at: str                 # WorldState.at
    front_blocked: bool     # front sector blocked by something that is not another robot


def edges_of_actor(wm: WorldMap, actor: Actor, clearance: float = ACTOR_EDGE_CLEARANCE) -> tuple[str, ...]:
    """Undirected ids of the edges this actor stands on, sorted."""
    nodes, reach = wm.nodes, ACTOR_RADIUS[actor.type] + clearance
    return tuple(sorted(N.edge_id(a, b) for a, b in wm.edges
                        if dist_to_segment(actor.x, actor.y, nodes[a].x, nodes[a].y, nodes[b].x, nodes[b].y) < reach))


def edges_under_actors(wm: WorldMap, actors: Iterable[Actor],
                       clearance: float = ACTOR_EDGE_CLEARANCE) -> dict[str, str]:
    """edge id -> id of the first actor (by id) standing on it, ignoring appear / disappear."""
    out: dict[str, str] = {}
    for actor in sorted(actors, key=lambda a: a.id):
        for e in edges_of_actor(wm, actor, clearance):
            out.setdefault(e, actor.id)
    return out


class BlockedEdges:
    def __init__(self, wm: WorldMap, actors: Iterable[Actor] | None = None, *,
                 block_after: float = BLOCK_AFTER, actor_edge_clearance: float = ACTOR_EDGE_CLEARANCE):
        if not (math.isfinite(block_after) and block_after >= 0):
            raise ValueError(f"block_after must be >= 0 s, got {block_after}")
        self.block_after = block_after
        self.actors = tuple(sorted(wm.actors if actors is None else actors, key=lambda a: a.id))
        self._actor_edges = {a.id: edges_of_actor(wm, a, actor_edge_clearance) for a in self.actors}
        self.by_actor: dict[str, str] = {}                          # edge -> actor on it, now
        self.by_lidar: dict[str, str] = {}                          # edge -> robot that saw it
        self._since: dict[str, tuple[str, float]] = {}              # robot -> (edge, first blocked time)
        self._prev_at: dict[str, str] = {}                          # robot -> its at last tick
        self._last_now: Optional[float] = None

    @property
    def edges(self) -> tuple[str, ...]:
        return tuple(sorted(set(self.by_actor) | set(self.by_lidar)))

    def update(self, now: float, robots: Mapping[str, RobotTick]) -> list[EdgeEvent]:
        """One tick at sim time `now` [s]. Returns the changes, in a stable order."""
        if self._last_now is not None and now < self._last_now:
            # The sim clock went back (a reset): timers started before it mean nothing now.
            self._since.clear()
            self._prev_at.clear()
        self._last_now = now

        events = self._update_actors(now)
        for robot in sorted(robots):
            tick = robots[robot]
            events += self._clear_if_driven(robot, tick.at)
            events += self._block_if_stuck(robot, tick, now)
            self._prev_at[robot] = tick.at
        for robot in set(self._since) - set(robots):
            del self._since[robot]
        return events

    def _update_actors(self, now: float) -> list[EdgeEvent]:
        """Actor blocks at `now`: an edge is blocked from when an actor on it appears until the
        last actor on it disappears. The first call announces every actor that is there."""
        current: dict[str, str] = {}
        for a in self.actors:
            if a.present(now):
                for e in self._actor_edges[a.id]:
                    current.setdefault(e, a.id)
        events = [EdgeEvent(EDGE_BLOCKED, e, ACTOR, detail={"actor": current[e]})
                  for e in sorted(set(current) - set(self.by_actor))]
        for e in sorted(set(self.by_actor) - set(current)):
            seen_by = self.by_lidar.pop(e, None)
            for robot in [r for r, (edge, _) in self._since.items() if edge == e]:
                del self._since[robot]
            detail = {"actor": self.by_actor[e], "removed": True}
            if seen_by is not None:
                detail["lidar_block_by"] = seen_by
            events.append(EdgeEvent(EDGE_CLEARED, e, ACTOR, detail=detail))
        self.by_actor = current
        return events

    def _clear_if_driven(self, robot: str, at: str) -> list[EdgeEvent]:
        prev = self._prev_at.get(robot)
        if prev is None or N.TRAVEL_SEP not in prev or N.TRAVEL_SEP in at:
            return []
        a, b = prev.split(N.TRAVEL_SEP, 1)
        edge = N.edge_id(a, b)
        if at != b or edge not in self.by_lidar:
            return []
        seen_by = self.by_lidar.pop(edge)
        still = edge in self.by_actor
        return [EdgeEvent(EDGE_CLEARED, edge, LIDAR, robot,
                          {"driven_by": robot, "blocked_by": seen_by, "still_blocked_by_actor": still})]

    def _block_if_stuck(self, robot: str, tick: RobotTick, now: float) -> list[EdgeEvent]:
        edge = N.edge_from_at(tick.at)
        if edge is None or not tick.front_blocked:
            self._since.pop(robot, None)
            return []
        since = self._since.get(robot)
        if since is None or since[0] != edge:
            self._since[robot] = (edge, now)
            since = self._since[robot]
        if now - since[1] < self.block_after or edge in self.by_lidar:
            return []
        self.by_lidar[edge] = robot
        return [EdgeEvent(EDGE_BLOCKED, edge, LIDAR, robot,
                          {"at": tick.at, "blocked_for_s": round(now - since[1], 3),
                           "also_blocked_by_actor": edge in self.by_actor})]
