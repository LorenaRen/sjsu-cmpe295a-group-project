"""Plan executor core (Module 6, first version: no CBF yet). Pure Python, no ROS.

Drives every robot through its tasks of the approved TeamPlan the way the gate's compiler times them
(fleet_checker/adapters/compiler.py, "ASSUMPTIONS ... Module 6"), so the plan the gate checked is the
plan that runs:

  action         leaves when                                  done when
  navigate       previous task done and every depends_on done it arrives
  wait           previous task done (not waiting for deps)    it has arrived and every depends_on is done
  hold_position  like navigate                                it arrives; the last task's robot stays there

  - Tasks run in list order; depends_on may name other robots' tasks and is enforced by events (a task
    is done when this executor saw it finish), not by the compiler's estimated times.
  - Routes are the compiler's: its own shortest path (same tie-break) on the graph without the blocked
    edges, from the node the robot is at (a robot between two nodes first finishes its edge, as the
    compiler's lead-in does).
  - A robot the plan gives no task stays where it is.

Rerouting (guide, Module 6): when an edge on a robot's remaining route becomes blocked, the robot
reroutes from the next node it reaches; if it is driving the blocked edge itself, it turns back to the
node it came from first. With no route left it holds at that node and its task fails with
edge_blocked. The planner is told through TaskStatus; replanning on it is Module 4's.

Step with the robots' poses at a fixed rate; each step returns one (v, w) per robot and the TaskStatus
events that happened.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Collection, Mapping, NamedTuple, Optional

from fleet_checker.adapters.compiler import _shortest_path
from fleet_checker.adapters.sim_map import SimMap
from mrs_common import names as N
from mrs_common import reasons as R
from mrs_common.plan_schema import Action, Task, TeamPlan

from .controller import Limits, Pose, go_to

STARTED, REACHED, DONE, FAILED = "started", "reached", "done", "failed"   # TaskStatus.STATE_*


class Event(NamedTuple):
    robot_id: str
    task_id: str
    state: str        # STARTED, REACHED, DONE or FAILED
    waypoint: str     # the node reached, or the task's target
    detail: str = ""


@dataclass
class _Robot:
    robot_id: str
    tasks: list[Task]
    node: str                               # the node the robot is at, or the next one it will reach
    waypoints: list[str] = field(default_factory=list)   # nodes still to drive to, in order
    index: int = 0                          # current task
    active: bool = False                    # the current task has started
    arrived: bool = False                   # the current task's target is reached
    reroute: bool = False                   # recompute the route once the next waypoint is reached
    failed: str = ""                        # reason the robot stopped early

    @property
    def task(self) -> Optional[Task]:
        return self.tasks[self.index] if self.index < len(self.tasks) else None

    @property
    def finished(self) -> bool:
        return self.task is None or bool(self.failed)


class Executor:
    """Runs one TeamPlan at a time; set_plan() replaces it (a replan, or the hold-all fallback)."""

    def __init__(self, sim_map: SimMap, *, limits: Limits = Limits(),
                 waypoint_tolerance: float = 0.15, goal_tolerance: float = 0.08):
        self.map = sim_map
        self.limits = limits
        self.waypoint_tolerance = waypoint_tolerance   # [m] passing through a node
        self.goal_tolerance = goal_tolerance           # [m] stopping at a task's target
        self.robots: dict[str, _Robot] = {}
        self.done_tasks: set[str] = set()
        self.blocked: frozenset[frozenset[str]] = frozenset()
        self.plan: Optional[TeamPlan] = None

    # ------------------------------------------------------------------ plan and map updates

    def set_plan(self, plan: TeamPlan, at: Mapping[str, str]) -> list[Event]:
        """Start plan. at: robot_id -> where each robot is now, "node" or "a->b" (WorldState.at);
        every robot of the fleet, also those the plan gives no task."""
        self.plan = plan
        self.done_tasks = set()
        self.robots = {}
        for robot_id, where in at.items():
            node, lead_in = where, []
            if N.TRAVEL_SEP in where:                 # on an edge: finish it first, as the compiler does
                node = where.split(N.TRAVEL_SEP)[1]
                lead_in = [node]
            if node not in self.map.positions:
                raise ValueError(f"{robot_id} is at {where!r}, which is not on map {self.map.name!r}")
            self.robots[robot_id] = _Robot(robot_id, list(plan.tasks_of(robot_id)), node, waypoints=lead_in)
        unknown = [r for r in plan.robot_ids if r not in self.robots]
        if unknown:
            raise ValueError(f"plan has robots with no known position: {unknown}")
        return []

    def set_blocked(self, edges: Collection[tuple[str, str]]) -> list[Event]:
        """The blocked edges now (TeamState.blocked_edges as node pairs). Reroutes whoever needs to."""
        blocked = frozenset(frozenset(e) for e in edges if tuple(e) in self.map.pieces)
        if blocked == self.blocked:
            return []
        newly = blocked - self.blocked
        self.blocked = blocked
        events = []
        for r in self.robots.values():
            if not (r.active and r.waypoints and newly):
                continue
            hops = list(zip([r.node] + r.waypoints, r.waypoints))
            if not any(frozenset(h) in newly for h in hops):
                continue
            if frozenset(hops[0]) in newly and r.waypoints[0] != r.node:
                # driving the blocked edge itself: back to where it came from, then a new route
                r.node, r.waypoints = r.waypoints[0], [r.node]
            else:
                r.waypoints = r.waypoints[:1]
            r.reroute = True
            edge = next(N.edge_id(*h) for h in hops if frozenset(h) in newly)
            events.append(Event(r.robot_id, r.task.task_id, STARTED, r.waypoints[0],
                                f"{R.EDGE_BLOCKED}: {edge}; rerouting from {r.waypoints[0]}"))
        return events

    # ------------------------------------------------------------------ stepping

    def all_done(self) -> bool:
        return self.plan is not None and all(r.finished for r in self.robots.values())

    def step(self, poses: Mapping[str, Pose]) -> tuple[dict[str, tuple[float, float]], list[Event]]:
        commands: dict[str, tuple[float, float]] = {}
        events: list[Event] = []
        for robot_id, pose in poses.items():
            r = self.robots.get(robot_id)
            commands[robot_id] = (0.0, 0.0) if r is None else self._step_robot(r, pose, events)
        return commands, events

    def _step_robot(self, r: _Robot, pose: Pose, events: list[Event]) -> tuple[float, float]:
        if not r.active and r.waypoints:             # lead-in: finish the edge before any task
            return self._drive(r, pose, events, task_id="")
        while not r.finished:
            task = r.task
            if not r.active:
                if not self._may_leave(task):
                    return 0.0, 0.0
                path = _shortest_path(self.map.neighbors, r.node, task.target, self.blocked)
                if path is None:
                    r.failed = R.NO_ROUTE
                    events.append(Event(r.robot_id, task.task_id, FAILED, task.target,
                                        f"{R.NO_ROUTE}: no route from {r.node} to {task.target}"))
                    return 0.0, 0.0
                r.active, r.arrived, r.waypoints = True, False, path
                events.append(Event(r.robot_id, task.task_id, STARTED, task.target,
                                    "route " + " -> ".join(path)))
            if not r.arrived:
                v_w = self._drive(r, pose, events, task_id=task.task_id)
                if not r.arrived or r.finished:
                    return v_w
            if task.action == Action.WAIT and not all(d in self.done_tasks for d in task.depends_on):
                return 0.0, 0.0
            self.done_tasks.add(task.task_id)
            events.append(Event(r.robot_id, task.task_id, DONE, task.target))
            r.index, r.active = r.index + 1, False
        return 0.0, 0.0

    def _may_leave(self, task: Task) -> bool:
        if task.action == Action.WAIT:
            return True
        return all(d in self.done_tasks for d in task.depends_on)

    def _drive(self, r: _Robot, pose: Pose, events: list[Event], task_id: str) -> tuple[float, float]:
        """Drive towards the next waypoint; on reaching it, move on to the one after."""
        while r.waypoints:
            target = r.waypoints[0]
            last = len(r.waypoints) == 1
            tol = self.goal_tolerance if last else self.waypoint_tolerance
            v, w, reached = go_to(pose, self.map.positions[target], tol, self.limits)
            if not reached:
                return v, w
            r.waypoints.pop(0)
            r.node = target
            if task_id:
                events.append(Event(r.robot_id, task_id, REACHED, target))
            if r.reroute and r.active:
                r.reroute = False
                task = r.task
                path = _shortest_path(self.map.neighbors, r.node, task.target, self.blocked)
                if path is None:
                    r.failed = R.EDGE_BLOCKED
                    events.append(Event(r.robot_id, task.task_id, FAILED, r.node,
                                        f"{R.EDGE_BLOCKED}: no route from {r.node} to {task.target}; "
                                        "holding here"))
                    return 0.0, 0.0
                r.waypoints = path[1:]
        if r.active:
            r.arrived = True
        return 0.0, 0.0
