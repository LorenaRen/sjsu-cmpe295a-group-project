"""Blocked edges: actors standing on an edge (while they are there), and a front blocked for 3 s."""
import pytest

from mrs_sim.world_map import Actor, list_worlds, load_world_map
from mrs_world_state.blocked import (ACTOR, EDGE_BLOCKED, EDGE_CLEARED, LIDAR, BlockedEdges, RobotTick,
                                     edges_under_actors)

STUCK, FREE = True, False


@pytest.fixture
def aisle():
    return load_world_map("narrow_aisle")[0]


def tick(**robots):
    return {r: RobotTick(at, front) for r, (at, front) in robots.items()}


@pytest.mark.parametrize("world", list_worlds())
def test_shipped_actors_block_nothing(world):
    """mrs_sim keeps every actor clear of the paths, so robots can pass: none blocks an edge."""
    wm = load_world_map(world)[0]
    assert edges_under_actors(wm, wm.actors) == {}


def test_actor_on_an_edge(aisle):
    box = Actor(id="box_1", type="obstacle", x=4.0, y=0.1)
    b = BlockedEdges(aisle, [box])
    events = b.update(0.0, {})
    assert b.edges == ("aisle_mid--aisle_w",)
    assert [(e.kind, e.edge, e.cause, e.detail) for e in events] == [
        (EDGE_BLOCKED, "aisle_mid--aisle_w", ACTOR, {"actor": "box_1"})]
    assert b.update(0.5, {}) == []          # announced once


def test_front_blocked_for_3_s_blocks_the_edge(aisle):
    b = BlockedEdges(aisle, [])
    for t in (0.0, 1.0, 2.0, 2.5):
        assert b.update(t, tick(robot_a=("aisle_w->aisle_mid", STUCK))) == []
    events = b.update(3.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    assert [(e.kind, e.edge, e.cause, e.robot_id) for e in events] == [
        (EDGE_BLOCKED, "aisle_mid--aisle_w", LIDAR, "robot_a")]
    assert b.edges == ("aisle_mid--aisle_w",)
    assert b.update(3.5, tick(robot_a=("aisle_w->aisle_mid", STUCK))) == []   # no repeat


def test_a_gap_restarts_the_timer(aisle):
    b = BlockedEdges(aisle, [])
    b.update(0.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    b.update(2.0, tick(robot_a=("aisle_w->aisle_mid", FREE)))
    b.update(2.5, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    assert b.update(5.0, tick(robot_a=("aisle_w->aisle_mid", STUCK))) == []
    assert len(b.update(5.5, tick(robot_a=("aisle_w->aisle_mid", STUCK)))) == 1


def test_blocked_at_a_node_does_not_count(aisle):
    b = BlockedEdges(aisle, [])
    for t in range(10):
        assert b.update(float(t), tick(robot_a=("aisle_mid", STUCK))) == []


def test_driving_the_whole_edge_clears_it(aisle):
    b = BlockedEdges(aisle, [], block_after=0.0)
    b.update(0.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    assert b.edges == ("aisle_mid--aisle_w",)
    b.update(10.0, tick(robot_b=("aisle_mid->aisle_w", FREE)))
    events = b.update(11.0, tick(robot_b=("aisle_w", FREE)))
    assert [(e.kind, e.edge, e.robot_id) for e in events] == [(EDGE_CLEARED, "aisle_mid--aisle_w", "robot_b")]
    assert b.edges == ()


def test_turning_back_does_not_clear_it(aisle):
    b = BlockedEdges(aisle, [], block_after=0.0)
    b.update(0.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    b.update(1.0, tick(robot_a=("aisle_w->aisle_mid", FREE)))
    assert b.update(2.0, tick(robot_a=("aisle_w", FREE))) == []   # back where it came from
    assert b.edges == ("aisle_mid--aisle_w",)


def test_sim_clock_reset_restarts_timers(aisle):
    b = BlockedEdges(aisle, [])
    b.update(100.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    b.update(1.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))      # clock went back
    assert b.update(3.5, tick(robot_a=("aisle_w->aisle_mid", STUCK))) == []
    assert len(b.update(4.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))) == 1


def test_bad_block_after(aisle):
    with pytest.raises(ValueError):
        BlockedEdges(aisle, [], block_after=-1.0)


# ---- timed actors (Module 3 step 4) -------------------------------------------------------------
def test_popin_blocks_while_there_and_clears_when_removed(aisle):
    box = Actor(id="box_1", type="obstacle", x=4.0, y=0.1, appear=15.0, disappear=90.0)
    b = BlockedEdges(aisle, [box])
    assert b.update(0.0, {}) == [] and b.edges == ()
    assert b.update(14.5, {}) == []
    events = b.update(15.0, {})
    assert [(e.kind, e.edge, e.cause, e.detail) for e in events] == [
        (EDGE_BLOCKED, "aisle_mid--aisle_w", ACTOR, {"actor": "box_1"})]
    assert b.update(50.0, {}) == [] and b.edges == ("aisle_mid--aisle_w",)
    events = b.update(90.0, {})
    assert [(e.kind, e.edge, e.cause, e.detail) for e in events] == [
        (EDGE_CLEARED, "aisle_mid--aisle_w", ACTOR, {"actor": "box_1", "removed": True})]
    assert b.edges == ()
    assert b.update(100.0, {}) == []


def test_removing_the_actor_also_clears_the_lidar_block_it_caused(aisle):
    box = Actor(id="box_1", type="obstacle", x=4.0, y=0.1, appear=5.0, disappear=20.0)
    b = BlockedEdges(aisle, [box], block_after=3.0)
    b.update(5.0, {})
    for t in (6.0, 7.0, 8.0, 9.0):          # robot_a drives up to the box and stays stuck
        events = b.update(t, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    assert [(e.kind, e.cause) for e in events] == [(EDGE_BLOCKED, LIDAR)]
    assert events[0].detail["also_blocked_by_actor"] is True
    events = b.update(20.0, tick(robot_a=("aisle_w->aisle_mid", FREE)))
    assert [(e.kind, e.edge, e.cause) for e in events] == [(EDGE_CLEARED, "aisle_mid--aisle_w", ACTOR)]
    assert events[0].detail == {"actor": "box_1", "removed": True, "lidar_block_by": "robot_a"}
    assert b.edges == () and b.by_lidar == {}


def test_a_second_actor_keeps_the_edge_blocked(aisle):
    early = Actor(id="box_1", type="obstacle", x=4.0, y=0.1, disappear=10.0)
    late = Actor(id="box_2", type="obstacle", x=5.0, y=-0.1, appear=5.0)
    b = BlockedEdges(aisle, [early, late])
    assert [e.detail["actor"] for e in b.update(0.0, {})] == ["box_1"]
    assert b.update(5.0, {}) == []          # already blocked
    assert b.update(10.0, {}) == []         # box_1 gone, box_2 still on it
    assert b.by_actor == {"aisle_mid--aisle_w": "box_2"}


def test_clock_reset_brings_a_removed_actor_back(aisle):
    box = Actor(id="box_1", type="obstacle", x=4.0, y=0.1, appear=15.0, disappear=90.0)
    b = BlockedEdges(aisle, [box])
    b.update(50.0, {})
    assert [e.kind for e in b.update(95.0, {})] == [EDGE_CLEARED]
    assert b.update(1.0, {}) == []          # reset: before appear, nothing to block
    assert [e.kind for e in b.update(16.0, {})] == [EDGE_BLOCKED]


def test_a_robot_waiting_at_a_removed_actor_does_not_block_the_edge_again(aisle):
    """Seen in Gazebo: the scan of the tick the box goes still shows it. That must not re-block the
    edge; only another 3 s of blocked front would."""
    box = Actor(id="box_1", type="obstacle", x=4.0, y=0.1, appear=5.0, disappear=20.0)
    b = BlockedEdges(aisle, [box], block_after=3.0)
    for t in (5.0, 10.0, 15.0, 19.5):
        b.update(t, tick(robot_a=("aisle_w->aisle_mid", STUCK)))
    events = b.update(20.0, tick(robot_a=("aisle_w->aisle_mid", STUCK)))      # stale scan
    assert [(e.kind, e.cause) for e in events] == [(EDGE_CLEARED, ACTOR)]
    assert b.edges == ()
    assert b.update(20.5, tick(robot_a=("aisle_w->aisle_mid", FREE))) == []
    assert b.edges == ()
