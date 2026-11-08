"""Blocked edges: actors standing on an edge, and a front blocked for 3 s on an edge."""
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
    assert b.edges == ("aisle_mid--aisle_w",)
    events = b.update(0.0, {})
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
