"""WorldState.at: node within 0.5 m, else the edge in the direction of travel."""
import math

import pytest

from mrs_common import names as N
from mrs_sim.world_map import load_world_map
from mrs_world_state.locate import Locator, dist_to_segment

EAST, WEST = 0.0, math.pi


@pytest.fixture
def aisle():
    return load_world_map("narrow_aisle")[0]


def test_at_a_node(aisle):
    loc = Locator(aisle)
    assert loc.locate(0.1, 0.1, EAST) == "room_w"
    assert loc.last_node == "room_w"


def test_node_radius_boundary(aisle):
    assert Locator(aisle).locate(0.5, 0.0, EAST) == "room_w"
    assert Locator(aisle).locate(0.51, 0.0, EAST) == "room_w->aisle_w"


def test_direction_comes_from_the_last_node_not_the_heading(aisle):
    loc = Locator(aisle)
    loc.locate(0.0, 0.0, EAST)                                   # at room_w
    assert loc.locate(1.3, 0.0, WEST) == "room_w->aisle_w"       # facing back, still left room_w


def test_driving_back_from_the_far_node(aisle):
    loc = Locator(aisle)
    loc.locate(2.6, 0.0, WEST)                                   # at aisle_w
    assert loc.locate(1.3, 0.0, EAST) == "aisle_w->room_w"


def test_heading_decides_without_a_last_node(aisle):
    assert Locator(aisle).locate(4.3, 0.0, EAST) == "aisle_w->aisle_mid"
    assert Locator(aisle).locate(4.3, 0.0, WEST) == "aisle_mid->aisle_w"


def test_last_node_not_on_the_edge_falls_back_to_heading(aisle):
    loc = Locator(aisle)
    loc.locate(0.0, 0.0, EAST)                                   # at room_w
    assert loc.locate(4.3, 0.0, WEST) == "aisle_mid->aisle_w"    # jumped: room_w is not an end


def test_every_edge_answer_is_a_directed_edge_of_the_map(aisle):
    """The gate rejects an `at` that is not an edge of the map (starts.start_from)."""
    directed = {(a, b) for a, b in aisle.edges} | {(b, a) for a, b in aisle.edges}
    loc = Locator(aisle)
    for i in range(121):
        x = -1.0 + i * 0.12
        for yaw in (EAST, WEST):
            at = loc.locate(x, 0.0, yaw)
            if N.TRAVEL_SEP in at:
                assert tuple(at.split(N.TRAVEL_SEP)) in directed, at
            else:
                assert at in aisle.nodes


def test_dist_to_segment():
    assert dist_to_segment(1, 1, 0, 0, 2, 0) == pytest.approx(1.0)
    assert dist_to_segment(-1, 0, 0, 0, 2, 0) == pytest.approx(1.0)   # beyond an end
    assert dist_to_segment(3, 4, 0, 0, 0, 0) == pytest.approx(5.0)    # a point segment


def test_bad_radius(aisle):
    with pytest.raises(ValueError):
        Locator(aisle, node_radius=0.0)
