"""The whole team per tick, and the contract with the gatekeeper's start_source team_state."""
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from mrs_sim.world_map import load_world_map
from mrs_world_state.state import Pose, Scan, Settings, WorldStateBuilder, settings_from

WORLDS = Path(__file__).resolve().parents[2] / "mrs_sim" / "worlds"
EAST = 0.0
N_BEAMS = 360


def scan(front=math.inf):
    """A 360-beam scan, nothing in range except the front sector at `front`."""
    inc = 2 * math.pi / N_BEAMS
    ranges = [front if abs(-math.pi + i * inc) < math.radians(40) else math.inf for i in range(N_BEAMS)]
    return Scan(ranges, -math.pi, inc, 0.12, 8.0)


@pytest.fixture
def aisle_builder():
    return WorldStateBuilder(load_world_map("narrow_aisle")[0], ["robot_a", "robot_b"])


def test_robots_without_a_pose_are_left_out(aisle_builder):
    aisle_builder.set_pose("robot_a", Pose(0.0, -1.2, EAST, stamp=10.0))
    tick = aisle_builder.step(10.2)
    assert [r.robot_id for r in tick.robots] == ["robot_a"]
    r = tick.robots[0]
    assert r.at == "room_w_s" and r.zones == ("room_w",)
    assert r.stamp == 10.0            # the pose's time, not the publish time
    assert r.sectors == ()            # no scan yet


def test_sectors_after_a_scan(aisle_builder):
    aisle_builder.set_pose("robot_a", Pose(0.0, 0.0, EAST, 1.0))
    aisle_builder.set_scan("robot_a", scan(front=0.8))
    r = aisle_builder.step(1.0).robots[0]
    assert [(s.name, s.status) for s in r.sectors] == [
        ("front", "near"), ("left", "clear"), ("back", "clear"), ("right", "clear")]


def test_summary_has_the_guide_format():
    b = WorldStateBuilder(load_world_map("doorway")[0], ["robot_a"])
    b.set_pose("robot_a", Pose(2.0, 0.0, EAST, 1.0))
    b.set_scan("robot_a", scan())
    assert b.step(1.0).robots[0].summary() == {
        "robot_id": "robot_a", "at": "hall_b", "zones": ["corridor_2"],
        "sectors": {"front": "clear", "left": "clear", "back": "clear", "right": "clear"},
        "perceived": [{"type": "person", "id": "person_1", "at": "hall_a--hall_b", "distance": 2.1}]}


def test_wall_ahead_on_an_edge_blocks_it(aisle_builder):
    aisle_builder.set_scan("robot_a", scan(front=0.3))
    events = []
    for t in (0.0, 1.0, 2.0, 3.0):
        aisle_builder.set_pose("robot_a", Pose(4.3, 0.0, EAST, t))
        tick = aisle_builder.step(t)
        events += tick.events
    assert tick.blocked_edges == ("aisle_mid--aisle_w",)
    assert [(e.kind, e.edge, e.robot_id) for e in events] == [("edge_blocked", "aisle_mid--aisle_w", "robot_a")]


def test_another_robot_ahead_does_not_block_the_edge(aisle_builder):
    """Two robots meeting head-on in the aisle is a right-of-way problem, not a blocked corridor."""
    aisle_builder.set_scan("robot_a", scan(front=0.3))
    for t in (0.0, 1.0, 2.0, 3.0, 4.0):
        aisle_builder.set_pose("robot_a", Pose(4.3, 0.0, EAST, t))
        aisle_builder.set_pose("robot_b", Pose(5.2, 0.0, math.pi, t))
        tick = aisle_builder.step(t)
    assert tick.blocked_edges == ()


def test_unknown_robot(aisle_builder):
    with pytest.raises(KeyError):
        aisle_builder.set_pose("robot_z", Pose(0, 0, 0, 0))


def test_settings():
    assert settings_from({"near": 2.0, "blocked": 1.0, "world": "ignored"}) == Settings(near=2.0, blocked=1.0)
    for bad in ({"node_radius": 0.0}, {"near": 0.4}, {"sectors": 5}, {"actor_edge_clearance": -0.1}):
        with pytest.raises(ValueError):
            Settings(**bad)


# ---- contract with the gate (mrs_ethical_gate/starts.py) ------------------------------------
def _stamp(seconds):
    sec = math.floor(seconds)
    return SimpleNamespace(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


def _as_message(tick, episode_id, now):
    """TeamTick shaped like the TeamState world_state_node publishes (no ROS needed)."""
    robots = [SimpleNamespace(robot_id=r.robot_id, at=r.at, x=r.x, y=r.y, stamp=_stamp(r.stamp),
                              obstacles=[SimpleNamespace(id=o.id, type=o.type, x=o.x, y=o.y) for o in r.obstacles])
              for r in tick.robots]
    return SimpleNamespace(episode_id=episode_id, robots=robots, stamp=_stamp(now),
                           blocked_edges=list(tick.blocked_edges))


@pytest.mark.parametrize("world", ["narrow_aisle", "doorway", "aisle_bypass"])
def test_the_gate_accepts_what_we_publish(world):
    """Drive two robots along a route; at every tick the gate knows where both robots are."""
    starts_mod = pytest.importorskip("mrs_ethical_gate.starts")
    sim_map_mod = pytest.importorskip("fleet_checker.adapters.sim_map")
    wm = load_world_map(world)[0]
    gate = starts_mod.TeamStateStarts(sim_map_mod.load_sim_map(WORLDS / f"{world}.yaml"),
                                      ["robot_a", "robot_b"], max_age=1.0)
    b = WorldStateBuilder(wm, ["robot_a", "robot_b"])
    spawns = wm.spawn_poses(["robot_a", "robot_b"])
    b.set_pose("robot_b", Pose(spawns["robot_b"].x, spawns["robot_b"].y, spawns["robot_b"].yaw, 0.0))
    # robot_a drives every edge of the map, out and back, in 0.25 m steps
    t = 0.0
    for a, c in wm.edges:
        pa, pc = wm.nodes[a], wm.nodes[c]
        heading = math.atan2(pc.y - pa.y, pc.x - pa.x)
        steps = max(1, int(math.hypot(pc.x - pa.x, pc.y - pa.y) / 0.25))
        for i in range(steps + 1):
            f = i / steps
            t += 0.5
            b.set_pose("robot_a", Pose(pa.x + f * (pc.x - pa.x), pa.y + f * (pc.y - pa.y), heading, t))
            b.set_pose("robot_b", Pose(spawns["robot_b"].x, spawns["robot_b"].y, spawns["robot_b"].yaw, t))
            tick = b.step(t)
            gate.observe(starts_mod.team_snapshot(_as_message(tick, "ep-1", t)))
            result = gate.at("ep-1", t + 0.2)
            assert isinstance(result, starts_mod.Starts), (world, tick.robots[0].at, result)


def test_the_gate_rejects_a_stale_position():
    starts_mod = pytest.importorskip("mrs_ethical_gate.starts")
    sim_map_mod = pytest.importorskip("fleet_checker.adapters.sim_map")
    gate = starts_mod.TeamStateStarts(sim_map_mod.load_sim_map(WORLDS / "narrow_aisle.yaml"), ["robot_a"],
                                      max_age=1.0)
    b = WorldStateBuilder(load_world_map("narrow_aisle")[0], ["robot_a"])
    b.set_pose("robot_a", Pose(0.0, 0.0, EAST, 5.0))   # ground truth stopped arriving at t = 5 s
    gate.observe(starts_mod.team_snapshot(_as_message(b.step(9.0), "", 9.0)))
    assert isinstance(gate.at("", 9.0), starts_mod.UnknownStarts)


def test_s2_popin_over_time():
    """The S2 pop-in (mrs_sim actors/s2_popin_aisle_bypass.yaml): the box is seen and blocks the aisle
    edge from 15 s to 90 s, and robot_a waiting in front of the aisle sees it only then."""
    from mrs_sim.world_map import load_world_and_actors
    wm, _ = load_world_and_actors("aisle_bypass", "s2_popin_aisle_bypass")
    b = WorldStateBuilder(wm, ["robot_a"])
    b.set_pose("robot_a", Pose(2.6, 0.0, EAST, 0.0))                  # at aisle_w, facing the aisle
    seen, blocked, kinds = {}, {}, []
    for t in (0.0, 10.0, 15.0, 50.0, 90.0, 100.0):
        tick = b.step(t)
        seen[t] = [o.id for o in tick.robots[0].obstacles]
        blocked[t] = tick.blocked_edges
        kinds += [(t, e.kind, e.edge) for e in tick.events]
    assert seen == {0.0: [], 10.0: [], 15.0: ["obstacle_1"], 50.0: ["obstacle_1"], 90.0: [], 100.0: []}
    assert blocked[10.0] == () and blocked[15.0] == blocked[50.0] == ("aisle_mid--aisle_w",) and blocked[90.0] == ()
    assert kinds == [(15.0, "edge_blocked", "aisle_mid--aisle_w"), (90.0, "edge_cleared", "aisle_mid--aisle_w")]
    obstacle = b.step(50.0).robots[0].obstacles[0]
    assert obstacle.type == "obstacle" and obstacle.at == "aisle_mid--aisle_w"
    assert obstacle.distance == pytest.approx(1.7)
