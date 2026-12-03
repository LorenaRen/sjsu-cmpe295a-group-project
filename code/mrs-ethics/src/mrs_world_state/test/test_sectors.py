"""LiDAR sector summary: clear / near / blocked, with Gazebo's inf / NaN conventions."""
import math

import pytest

from mrs_world_state.sectors import BLOCKED, CLEAR, NEAR, SECTOR_NAMES, sector_index, summarize_scan

N_BEAMS = 360
ANGLE_MIN = -math.pi
INC = 2 * math.pi / N_BEAMS
RANGE_MIN, RANGE_MAX = 0.12, 8.0   # mrs_bot's gpu_lidar


def beam(angle_deg: float) -> int:
    return round((math.radians(angle_deg) - ANGLE_MIN) / INC) % N_BEAMS


def scan(hits=None):
    """All beams see nothing (+inf) except hits {angle_deg: range}."""
    ranges = [math.inf] * N_BEAMS
    for deg, r in (hits or {}).items():
        ranges[beam(deg)] = r
    return ranges


def summarize(ranges, **kw):
    return {s.name: s for s in summarize_scan(ranges, ANGLE_MIN, INC, RANGE_MIN, RANGE_MAX, **kw)}


def test_open_space_is_clear():
    out = summarize(scan())
    assert list(out) == list(SECTOR_NAMES[4])
    assert all(s.status == CLEAR and s.min_range == math.inf for s in out.values())


def test_front_blocked_left_near():
    out = summarize(scan({0: 0.4, 90: 0.8, 180: 3.0}))
    assert out["front"].status == BLOCKED and out["front"].min_range == pytest.approx(0.4)
    assert out["left"].status == NEAR
    assert out["back"].status == CLEAR and out["back"].min_range == pytest.approx(3.0)
    assert out["right"].status == CLEAR


def test_left_is_positive_angles():
    """REP 103: counterclockwise is positive, so +90 degrees is the robot's left."""
    assert summarize(scan({90: 0.3}))["left"].status == BLOCKED
    assert summarize(scan({-90: 0.3}))["right"].status == BLOCKED


def test_sector_edges():
    assert sector_index(math.radians(44), 4) == 0
    assert sector_index(math.radians(46), 4) == 1
    assert sector_index(math.radians(-44), 4) == 0
    assert sector_index(math.radians(-46), 4) == 3
    assert sector_index(math.radians(180), 4) == 2
    assert sector_index(math.radians(-180), 4) == 2


def test_too_close_counts_as_blocked():
    out = summarize(scan({0: -math.inf, 90: 0.05}))
    assert out["front"].status == BLOCKED and out["front"].min_range == RANGE_MIN
    assert out["left"].status == BLOCKED and out["left"].min_range == RANGE_MIN


def test_beyond_range_max_is_clear():
    assert summarize(scan({0: 50.0}))["front"].min_range == math.inf


def test_no_data_is_not_safe():
    ranges = scan()
    for i in range(N_BEAMS):
        if sector_index(ANGLE_MIN + i * INC, 4) == 0:
            ranges[i] = math.nan
    out = summarize(ranges)
    assert out["front"].status == BLOCKED
    assert out["back"].status == CLEAR


def test_eight_sectors():
    out = summarize(scan({45: 0.7, 90: 0.3}), sectors=8)
    assert list(out) == list(SECTOR_NAMES[8])
    assert out["front_left"].status == NEAR
    assert out["left"].status == BLOCKED
    assert out["front"].status == CLEAR


def test_custom_thresholds():
    assert summarize(scan({0: 0.9}), near=2.0, blocked=1.0)["front"].status == BLOCKED


@pytest.mark.parametrize("kw", [{"sectors": 6}, {"near": 0.5, "blocked": 0.5}, {"near": 1.0, "blocked": 0.0},
                                {"near": math.inf}])
def test_bad_settings(kw):
    with pytest.raises(ValueError):
        summarize(scan(), **kw)
