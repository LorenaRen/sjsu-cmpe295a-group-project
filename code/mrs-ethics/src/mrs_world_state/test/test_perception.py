"""WorldState.obstacles: actors within the radius, in a zone the robot shares (no seeing through walls)."""
import math

import pytest

from mrs_sim.world_map import Actor, load_world_map
from mrs_world_state.perception import Perception, actor_at


@pytest.fixture
def doorway():
    return load_world_map("doorway")[0]


def test_robot_in_the_hall_sees_the_person(doorway):
    seen = Perception(doorway).perceived_by(2.0, 0.0)          # at hall_b
    assert [p.id for p in seen] == ["person_1"]
    p = seen[0]
    assert p.type == "person"
    assert p.at == "hall_a--hall_b"                           # beside that edge, no node within 0.5 m
    assert p.distance == pytest.approx(math.hypot(2.0, 0.6))


def test_no_seeing_through_walls(doorway):
    """room_2 is 2.5 m from the person, but behind a wall: no shared zone."""
    assert Perception(doorway).perceived_by(2.0, 2.5) == []


def test_out_of_range(doorway):
    assert Perception(doorway, radius=1.0).perceived_by(2.0, 0.0) == []


def test_nearest_first(doorway):
    actors = [Actor(id="box_far", type="obstacle", x=5.0, y=-0.6),
              Actor(id="box_near", type="obstacle", x=3.0, y=-0.6)]
    seen = Perception(doorway, actors).perceived_by(2.0, 0.0)
    assert [p.id for p in seen] == ["box_near", "box_far"]


def test_actor_at_a_node(doorway):
    assert actor_at(doorway, 6.2, 0.1) == "hall_a"


def test_bad_radius(doorway):
    with pytest.raises(ValueError):
        Perception(doorway, radius=-1.0)


def test_timed_actor_is_seen_only_while_there(doorway):
    box = Actor(id="box_1", type="obstacle", x=3.0, y=-0.6, appear=10.0, disappear=20.0)
    p = Perception(doorway, [box])
    assert [x.id for x in p.perceived_by(2.0, 0.0)] == ["box_1"]         # times ignored
    assert p.perceived_by(2.0, 0.0, now=5.0) == []
    assert [x.id for x in p.perceived_by(2.0, 0.0, now=10.0)] == ["box_1"]
    assert p.perceived_by(2.0, 0.0, now=20.0) == []
