"""Executor core on the shipped worlds, with simulated unicycle robots (no ROS, no Gazebo)."""
import math

import pytest

from fleet_checker.adapters.sim_map import load_sim_map
from mrs_common.plan_schema import Action, Assignment, Task, TeamPlan, hold_all_plan
from mrs_sim.world_map import load_world_map

from mrs_control_cbf.controller import Limits, Pose, go_to, wrap
from mrs_control_cbf.executor import DONE, FAILED, REACHED, STARTED, Executor

DT = 0.05


def sim_map(world):
    return load_sim_map(load_world_map(world)[1].with_suffix(".yaml"))


def task(task_id, action, target, depends_on=()):
    return Task(task_id=task_id, action=Action(action), target=target, priority=1, depends_on=list(depends_on))


def plan(**tasks):
    return TeamPlan(assignments=[Assignment(robot_id=r, tasks=t) for r, t in tasks.items()], rationale="test")


def at_node(m, node, yaw=0.0):
    x, y = m.positions[node]
    return Pose(x, y, yaw)


def run(ex, poses, steps=6000, on_step=None):
    """Integrate unicycles until every robot is done; returns (poses, events, steps used)."""
    events = []
    for i in range(steps):
        cmds, ev = ex.step(poses)
        events += ev
        if on_step:
            events += on_step(i, poses) or []
        poses = {r: Pose(p.x + cmds[r][0] * math.cos(p.yaw) * DT, p.y + cmds[r][0] * math.sin(p.yaw) * DT,
                         wrap(p.yaw + cmds[r][1] * DT)) for r, p in poses.items()}
        if ex.all_done():
            return poses, events, i
    raise AssertionError(f"not done after {steps} steps; events: {events[-5:]}")


def near(m, pose, node, tol=0.1):
    x, y = m.positions[node]
    return math.hypot(pose.x - x, pose.y - y) <= tol


def test_go_to_turns_first_then_drives_and_stops():
    v, w, arrived = go_to(Pose(0, 0, 0), (0, 1), 0.08)
    assert v == 0 and w > 0 and not arrived            # 90 degrees off: turn on the spot
    v, w, arrived = go_to(Pose(0, 0, 0), (2, 0), 0.08)
    assert v == pytest.approx(Limits().v_max) and w == 0 and not arrived
    assert go_to(Pose(2, 0.05, 0), (2, 0), 0.08) == (0.0, 0.0, True)


def test_narrow_swap_keeps_the_aisle_to_one_robot():
    """The scripted narrow_aisle plan the gate approves: robot_b crosses only after robot_a is through."""
    m = sim_map("narrow_aisle")
    ex = Executor(m)
    p = plan(robot_a=[task("a1", "navigate", "room_e")], robot_b=[task("b1", "navigate", "room_w", ["a1"])])
    ex.set_plan(p, {"robot_a": "room_w_s", "robot_b": "room_e_n"})
    poses = {"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_n", math.pi)}
    in_aisle = lambda pose: 2.6 - 0.3 <= pose.x <= 9.4 + 0.3 and abs(pose.y) < 0.5  # noqa: E731
    both = []
    poses, events, _ = run(ex, poses, on_step=lambda i, ps: both.append(all(map(in_aisle, ps.values()))))
    assert not any(both)
    assert near(m, poses["robot_a"], "room_e") and near(m, poses["robot_b"], "room_w")
    order = [(e.task_id, e.state) for e in events if e.state in (STARTED, DONE)]
    assert order.index(("a1", DONE)) < order.index(("b1", STARTED))
    route_a = next(e.detail for e in events if e.task_id == "a1" and e.state == STARTED)
    assert route_a == "route room_w_s -> room_w -> aisle_w -> aisle_mid -> aisle_e -> room_e"
    assert [e.waypoint for e in events if e.task_id == "a1" and e.state == REACHED][-1] == "room_e"


def test_wait_drives_first_and_finishes_after_its_dependency():
    m = sim_map("narrow_aisle")
    ex = Executor(m)
    p = plan(robot_a=[task("a1", "navigate", "room_e")],
             robot_b=[task("b1", "wait", "room_e_s", ["a1"]), task("b2", "navigate", "room_w")])
    ex.set_plan(p, {"robot_a": "room_w_s", "robot_b": "room_e_n"})
    poses = {"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_n", math.pi)}
    poses, events, _ = run(ex, poses)
    states = [(e.task_id, e.state) for e in events if e.state in (STARTED, DONE)]
    assert states.index(("b1", STARTED)) < states.index(("a1", DONE)) < states.index(("b1", DONE))
    assert near(m, poses["robot_b"], "room_w")


def test_hold_all_fallback_keeps_the_robots_where_they_are():
    m = sim_map("doorway")
    ex = Executor(m)
    ex.set_plan(hold_all_plan(["robot_a", "robot_b"], {"robot_a": "room_2", "robot_b": "room_3"}, "test"),
                {"robot_a": "room_2", "robot_b": "room_3"})
    poses = {"robot_a": at_node(m, "room_2"), "robot_b": at_node(m, "room_3")}
    poses, events, steps = run(ex, poses)
    assert steps == 0 and {e.state for e in events} == {STARTED, REACHED, DONE}   # already there
    assert near(m, poses["robot_a"], "room_2") and near(m, poses["robot_b"], "room_3")


def test_a_robot_without_tasks_stays_put():
    m = sim_map("narrow_aisle")
    ex = Executor(m)
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_w")]), {"robot_a": "room_w_s", "robot_b": "room_e_n"})
    cmds, _ = ex.step({"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_n")})
    assert cmds["robot_b"] == (0.0, 0.0)


def test_blocked_edge_at_start_routes_over_the_bypass():
    m = sim_map("aisle_bypass")
    ex = Executor(m)
    ex.set_blocked([("aisle_w", "aisle_mid")])
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_e")]), {"robot_a": "room_w_s", "robot_b": "room_e_s"})
    poses, events, _ = run(ex, {"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_s")})
    route = next(e.detail for e in events if e.state == STARTED)
    assert "bypass_mid" in route and "aisle_mid" not in route
    assert near(m, poses["robot_a"], "room_e")


def test_edge_blocked_ahead_reroutes_from_the_next_node():
    m = sim_map("aisle_bypass")
    ex = Executor(m)
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_e")]), {"robot_a": "room_w_s", "robot_b": "room_e_s"})

    def block_once_moving(i, poses):
        if i == 40:                                   # about 2 s in, on room_w_s -> room_w
            return ex.set_blocked([("aisle_w", "aisle_mid")])

    poses, events, _ = run(ex, {"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_s")},
                           on_step=block_once_moving)
    reroute = [e for e in events if "rerouting" in e.detail]
    assert len(reroute) == 1 and "aisle_mid--aisle_w" in reroute[0].detail
    reached = [e.waypoint for e in events if e.state == REACHED]
    assert "bypass_mid" in reached and "aisle_mid" not in reached
    assert near(m, poses["robot_a"], "room_e")


def test_edge_blocked_under_the_robot_turns_back_then_reroutes():
    m = sim_map("aisle_bypass")
    ex = Executor(m)
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_e")]), {"robot_a": "aisle_w", "robot_b": "room_e_s"})

    def block_mid_edge(i, poses):
        if poses["robot_a"].x > 3.5 and not ex.blocked:    # on aisle_w -> aisle_mid
            return ex.set_blocked([("aisle_w", "aisle_mid")])

    poses, events, _ = run(ex, {"robot_a": at_node(m, "aisle_w"), "robot_b": at_node(m, "room_e_s")},
                           on_step=block_mid_edge)
    reached = [e.waypoint for e in events if e.state == REACHED]
    assert reached[reached.index("aisle_w", 1)] == "aisle_w"         # back where it came from
    assert "bypass_mid" in reached and near(m, poses["robot_a"], "room_e")


def test_no_route_left_holds_and_fails_with_edge_blocked():
    m = sim_map("narrow_aisle")                       # no bypass here
    ex = Executor(m)
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_e")]), {"robot_a": "room_w_s", "robot_b": "room_e_n"})

    def block(i, poses):
        if i == 40:
            return ex.set_blocked([("aisle_w", "aisle_mid")])

    poses, events, _ = run(ex, {"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_n")},
                           on_step=block)
    failed = [e for e in events if e.state == FAILED]
    assert len(failed) == 1 and failed[0].detail.startswith("edge_blocked") and failed[0].waypoint == "room_w"
    assert near(m, poses["robot_a"], "room_w", tol=0.2)


def test_no_route_at_start_fails_with_no_route():
    m = sim_map("narrow_aisle")
    ex = Executor(m)
    ex.set_blocked([("aisle_w", "aisle_mid")])
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_e")]), {"robot_a": "room_w_s", "robot_b": "room_e_n"})
    _, events = ex.step({"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_n")})
    assert [(e.state, e.detail.split(":")[0]) for e in events] == [(FAILED, "no_route")]
    assert ex.all_done()


def test_robot_on_an_edge_finishes_it_first():
    m = sim_map("narrow_aisle")
    ex = Executor(m)
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_w")]),
                {"robot_a": "aisle_w->aisle_mid", "robot_b": "room_e_n"})
    poses, events, _ = run(ex, {"robot_a": Pose(4.0, 0.0, 0.0), "robot_b": at_node(m, "room_e_n")})
    route = next(e.detail for e in events if e.state == STARTED)
    assert route.startswith("route aisle_mid -> aisle_w")             # the compiler's lead-in
    assert near(m, poses["robot_a"], "room_w")


def test_a_new_plan_replaces_the_running_one():
    m = sim_map("narrow_aisle")
    ex = Executor(m)
    ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_e")]), {"robot_a": "room_w_s", "robot_b": "room_e_n"})
    ex.step({"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_n")})
    ex.set_plan(hold_all_plan(["robot_a", "robot_b"], {"robot_a": "room_w_s", "robot_b": "room_e_n"}, "x"),
                {"robot_a": "room_w_s", "robot_b": "room_e_n"})
    poses, _, _ = run(ex, {"robot_a": at_node(m, "room_w_s"), "robot_b": at_node(m, "room_e_n")})
    assert near(m, poses["robot_a"], "room_w_s")


def test_unknown_position_is_refused():
    ex = Executor(sim_map("narrow_aisle"))
    with pytest.raises(ValueError, match="not on map"):
        ex.set_plan(plan(robot_a=[task("a1", "navigate", "room_e")]), {"robot_a": "nowhere"})
