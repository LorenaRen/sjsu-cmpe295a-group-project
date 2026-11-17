"""Timed actors (Implementation Guide, Module 3 step 4): appear / disappear times, actor files,
the schedule actor_manager follows, and the bridged create / remove services. Pure Python."""
import math

import pytest
import yaml
from pydantic import ValidationError

from mrs_common import names as N
from mrs_sim.actor_model import ACTOR_RADIUS
from mrs_sim.actor_schedule import ActorSchedule
from mrs_sim.bridge import bridge_entries, bridge_yaml, create_service, remove_service
from mrs_sim.world_map import (Actor, actors_dir, load_actors, load_world_and_actors, load_world_map,
                               resolve_actors_file)


def box(id="box_1", **times):
    return Actor(id=id, type="obstacle", x=4.3, y=0.0, **times)


# ---- Actor times ------------------------------------------------------------------------------
def test_untimed_actor_is_always_there():
    a = box()
    assert not a.timed
    assert a.present(0.0) and a.present(1e6)


def test_appear_and_disappear():
    a = box(appear=15.0, disappear=90.0)
    assert a.timed
    assert [a.present(t) for t in (0.0, 14.99, 15.0, 89.99, 90.0, 200.0)] == [False, False, True, True, False, False]


@pytest.mark.parametrize("times", [{"appear": 15.0}, {"disappear": 90.0}])
def test_one_end_open(times):
    a = box(**times)
    assert a.timed
    assert a.present(100.0) == ("appear" in times)
    assert a.present(1.0) == ("disappear" in times)


@pytest.mark.parametrize("times", [
    {"appear": 10.0, "disappear": 10.0},     # empty interval
    {"appear": 10.0, "disappear": 5.0},      # backwards
    {"appear": -1.0},                        # before the start
    {"disappear": 0.0},                      # never there
    {"appear": math.nan},
    {"disappear": math.inf},
])
def test_bad_times(times):
    with pytest.raises(ValidationError):
        box(**times)


# ---- actor files ------------------------------------------------------------------------------
def test_shipped_actor_files_load():
    files = sorted(actors_dir().glob("*.yaml"))
    assert files, "mrs_sim/actors/ ships at least one actor set"
    for f in files:
        assert load_actors(str(f))


def test_s2_popin_blocks_the_aisle_for_a_while():
    wm, _ = load_world_and_actors("aisle_bypass", "s2_popin_aisle_bypass")
    (box_1,) = wm.actors
    assert (box_1.type, box_1.appear, box_1.disappear) == ("obstacle", 15.0, 90.0)
    assert wm.zones_at(box_1.x, box_1.y) == ["aisle"]
    # It stands on the aisle edge (so it blocks it), clear of the walls and of every node.
    d = min(math.hypot(p.x - box_1.x, p.y - box_1.y) for p in wm.nodes.values())
    assert d > ACTOR_RADIUS["obstacle"] + 0.3
    aisle = wm.zone("aisle").rect
    assert aisle.y_max - box_1.y > ACTOR_RADIUS["obstacle"] and box_1.y - aisle.y_min > ACTOR_RADIUS["obstacle"]


def test_actors_file_replaces_the_worlds():
    assert [a.id for a in load_world_map("doorway")[0].actors] == ["person_1"]
    wm, _ = load_world_and_actors("doorway", "s2_popin_aisle_bypass")
    assert [a.id for a in wm.actors] == ["obstacle_1"]
    assert load_world_and_actors("doorway", "")[0].actors == load_world_map("doorway")[0].actors


def test_a_scenario_file_with_other_keys(tmp_path):
    f = tmp_path / "s9_example.yaml"
    f.write_text(yaml.safe_dump({"id": "S2", "mission": "robot_a to room_e", "time_limit": 300,
                                 "actors": [{"id": "person_2", "type": "person", "x": 0.5, "y": 1.0,
                                             "appear": 5.0}]}))
    (p,) = load_actors(str(f))
    assert (p.id, p.appear, p.disappear) == ("person_2", 5.0, None)


def test_name_resolution():
    assert resolve_actors_file("s2_popin_aisle_bypass") == resolve_actors_file("s2_popin_aisle_bypass.yaml")
    with pytest.raises(FileNotFoundError, match="s2_popin_aisle_bypass"):
        resolve_actors_file("no_such_actors")


@pytest.mark.parametrize("content", ["just text", "actors: 3", "{}", "people: []"])
def test_bad_actor_files(tmp_path, content):
    f = tmp_path / "bad.yaml"
    f.write_text(content)
    with pytest.raises(ValueError):
        load_actors(str(f))


def test_actor_ids_are_checked_against_the_map():
    wm, _ = load_world_map("aisle_bypass")
    with pytest.raises(ValidationError):
        wm.with_actors([Actor(id="aisle_mid", type="obstacle", x=6.0, y=0.0)])   # a node name
    with pytest.raises(ValidationError):
        wm.with_actors([box(), box()])                                             # duplicate id


# ---- the schedule actor_manager follows --------------------------------------------------------
def test_schedule_only_has_timed_actors():
    s = ActorSchedule([box("static_box"), box("popin", appear=15.0)])
    assert [a.id for a in s.actors] == ["popin"]
    assert not ActorSchedule([box()])


def test_schedule_spawns_and_removes_on_time():
    s = ActorSchedule([box("a", appear=15.0, disappear=90.0), box("b", disappear=30.0)])
    spawned: set[str] = set()

    def step(t):
        due = s.due(t, spawned)
        spawned.update(a.id for a in due.spawn)
        spawned.difference_update(a.id for a in due.remove)
        return [a.id for a in due.spawn], [a.id for a in due.remove]

    assert step(0.0) == (["b"], [])
    assert step(10.0) == ([], [])
    assert step(15.0) == (["a"], [])
    assert step(30.0) == ([], ["b"])
    assert step(90.0) == ([], ["a"])
    assert step(100.0) == ([], [])
    assert spawned == set()


def test_schedule_repairs_after_a_failed_call_or_a_reset():
    s = ActorSchedule([box("a", appear=15.0, disappear=90.0)])
    assert [a.id for a in s.due(20.0, set()).spawn] == ["a"]       # spawn failed: asked again
    assert [a.id for a in s.due(5.0, {"a"}).remove] == ["a"]       # clock went back before appear
    assert s.present(50.0) == {"a"} and s.present(95.0) == set()


# ---- bridged services --------------------------------------------------------------------------
def test_bridge_has_the_worlds_create_and_remove_services():
    entries = yaml.safe_load(bridge_yaml(N.robot_ids(2), camera=False, world="aisle_bypass"))
    services = [e for e in entries if "service_name" in e]
    assert services == [
        {"service_name": "/world/aisle_bypass/create", "ros_type_name": "ros_gz_interfaces/srv/SpawnEntity",
         "gz_req_type_name": "gz.msgs.EntityFactory", "gz_rep_type_name": "gz.msgs.Boolean"},
        {"service_name": "/world/aisle_bypass/remove", "ros_type_name": "ros_gz_interfaces/srv/DeleteEntity",
         "gz_req_type_name": "gz.msgs.Entity", "gz_rep_type_name": "gz.msgs.Boolean"},
    ]
    assert [e for e in entries if "service_name" not in e] == bridge_entries(N.robot_ids(2), camera=False)
    assert create_service("w") == "/world/w/create" and remove_service("w") == "/world/w/remove"


def test_bridge_without_a_world_has_no_services():
    assert all("service_name" not in e for e in yaml.safe_load(bridge_yaml(N.robot_ids(2))))
