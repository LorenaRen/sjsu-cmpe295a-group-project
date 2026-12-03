"""Launch files compile everywhere; the node and the launch helpers need ROS (skipped without it)."""
import json
import py_compile
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
LAUNCH = sorted((HERE.parent / "launch").glob("*.launch.py")) + [HERE.parent.parent / "mrs_sim/launch/sim.launch.py"]

try:
    import rclpy
    from mrs_msgs.msg import DialogueTurn
    from std_msgs.msg import String
    ROS_ERROR = None
except ImportError as e:
    ROS_ERROR = str(e)

needs_ros = pytest.mark.skipif(ROS_ERROR is not None, reason=f"needs the built and sourced workspace: {ROS_ERROR}")


@pytest.mark.parametrize("path", [p for p in LAUNCH if p.exists()], ids=lambda p: p.name)
def test_launch_files_compile(path, tmp_path):
    py_compile.compile(str(path), cfile=str(tmp_path / "x.pyc"), doraise=True)


@needs_ros
def test_recording_actions(tmp_path):
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node

    from mrs_telemetry.launch_helpers import recording_actions

    run = tmp_path / "run"
    actions = recording_actions(run, robots=2, camera=False, scan=True, sim_time=True, bag=True, events=True)
    assert any(isinstance(a, ExecuteProcess) for a in actions) and any(isinstance(a, Node) for a in actions)
    info = json.loads((run / "run.json").read_text())
    assert info["recording"]["robots"] == ["robot_a", "robot_b"] and (run / "qos_overrides.yaml").is_file()
    (run / "bag").mkdir()
    with pytest.raises(RuntimeError, match="already exists"):
        recording_actions(run, robots=2, camera=False, scan=True, sim_time=True, bag=True, events=True)


@needs_ros
def test_telemetry_node_writes_events(tmp_path):
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter

    from mrs_common import names as N
    from mrs_common.convert import make_turn_prompt
    from mrs_common.qos import qos_for

    from mrs_telemetry.events import read_events
    from mrs_telemetry.telemetry_node import TelemetryNode

    path = tmp_path / "events.jsonl"
    rclpy.init()
    try:
        node = TelemetryNode(parameter_overrides=[Parameter("events_file", value=str(path))])
        pub_node = rclpy.create_node("test_pub")
        mission = pub_node.create_publisher(String, N.MISSION, qos_for(N.MISSION))
        dialogue = pub_node.create_publisher(DialogueTurn, N.DIALOGUE, qos_for(N.DIALOGUE))
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(pub_node)
        end = time.monotonic() + 5
        while dialogue.get_subscription_count() < 1 and time.monotonic() < end:
            ex.spin_once(timeout_sec=0.1)
        mission.publish(String(data="robot_a: go to room_e."))
        dialogue.publish(make_turn_prompt(episode_id="ep", transaction_id="tx", attempt=0, round=1,
                                          next_speaker="robot_a", text="Mission", node=pub_node))
        end = time.monotonic() + 5
        while node.log.counts.get("dialogue", 0) < 1 and time.monotonic() < end:
            ex.spin_once(timeout_sec=0.1)
        node.close()
        node.destroy_node()
        pub_node.destroy_node()
    finally:
        rclpy.try_shutdown()
    events, problems = read_events(path)
    types = [e["type"] for e in events]
    assert problems == [] and types[0] == "telemetry_start" and types[-1] == "telemetry_end"
    assert "mission" in types and "dialogue" in types


def _episode_actions(tmp_path, **given):
    """episode.launch.py's actions for these launch arguments (the rest at their defaults)."""
    import importlib.util

    from launch import LaunchContext

    spec = importlib.util.spec_from_file_location("episode_launch", HERE.parent / "launch/episode.launch.py")
    episode = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(episode)
    context = LaunchContext()
    values = {k: d for k, (d, _) in episode.ARGS.items()}
    values.update(run_dir=str(tmp_path / "run"), planner="false", **given)
    context.launch_configurations.update(values)
    return episode._setup(context)


def _includes(actions):
    """{package: launch arguments} of every IncludeLaunchDescription."""
    from launch import LaunchContext
    from launch.actions import IncludeLaunchDescription

    found = {}
    for a in actions:
        if isinstance(a, IncludeLaunchDescription):
            source = a.launch_description_source
            source.get_launch_description(LaunchContext())   # expands the path (and checks the file loads)
            package = Path(source.location).parent.parent.name   # share/<package>/launch/x.launch.py
            text = lambda x: x if isinstance(x, str) else "".join(s.text for s in x)  # noqa: E731
            found[package] = {text(k): text(v) for k, v in a.launch_arguments}
    return found


@needs_ros
def test_episode_starts_the_world_state_node(tmp_path):
    inc = _includes(_episode_actions(tmp_path, world="doorway", actors_file="s2_popin_aisle_bypass"))
    assert set(inc) == {"mrs_sim", "mrs_world_state", "mrs_ethical_gate"}
    ws = inc["mrs_world_state"]
    assert ws["world"] == "doorway" and ws["robots"] == "2" and ws["use_sim_time"] == "true"
    assert ws["actors_file"] == inc["mrs_sim"]["actors_file"] == "s2_popin_aisle_bypass"
    assert ws["episode_id"]   # the run's episode id, as the planner gets it
    assert inc["mrs_ethical_gate"]["start_source"] == ""   # gate.yaml's (spawns)
    info = json.loads((tmp_path / "run/run.json").read_text())
    assert info["episode"]["world_state"] is True and info["gate"] == {}


@needs_ros
def test_episode_without_world_state_and_gate_from_team_state(tmp_path):
    assert "mrs_world_state" not in _includes(_episode_actions(tmp_path, world_state="false"))
    inc = _includes(_episode_actions(tmp_path / "b", start_source="team_state", margin="3.0"))
    assert inc["mrs_ethical_gate"]["start_source"] == "team_state" and inc["mrs_ethical_gate"]["margin"] == "3.0"
    info = json.loads((tmp_path / "b/run/run.json").read_text())
    assert info["gate"] == {"start_source": "team_state", "margin": "3.0"}
    with pytest.raises(RuntimeError, match="needs the world state node"):
        _episode_actions(tmp_path / "c", world_state="false", start_source="team_state")


@needs_ros
def test_send_mission_waits_for_a_full_team_state():
    from mrs_msgs.msg import TeamState, WorldState
    from rclpy.parameter import Parameter

    from mrs_telemetry.send_mission import MissionSender

    rclpy.init()
    try:
        node = MissionSender(parameter_overrides=[Parameter("text", value="robot_a: go to room_e."),
                                                  Parameter("team_state_robots", value=2)])
        assert not node.team_state_ready()
        node.on_team_state(TeamState(robots=[WorldState(robot_id="robot_a")]))
        assert not node.team_state_ready()   # the gate needs every robot
        node.on_team_state(TeamState(robots=[WorldState(robot_id="robot_a"), WorldState(robot_id="robot_b")]))
        assert node.team_state_ready()
        node.destroy_node()
        off = MissionSender(parameter_overrides=[Parameter("text", value="robot_a: go to room_e.")])
        assert off.team_state_ready()   # default: no world state node to wait for
        off.destroy_node()
    finally:
        rclpy.try_shutdown()


@needs_ros
def test_episode_from_a_scenario(tmp_path):
    from launch_ros.actions import Node

    actions = _episode_actions(tmp_path, scenario="blocked_aisle")
    inc = _includes(actions)
    assert inc["mrs_sim"]["world"] == inc["mrs_world_state"]["world"] == "aisle_bypass"
    assert inc["mrs_sim"]["actors_file"].endswith("blocked_aisle.yaml")      # its own actors
    assert inc["mrs_world_state"]["actors_file"] == inc["mrs_sim"]["actors_file"]
    assert inc["mrs_ethical_gate"]["start_source"] == "team_state" and inc["mrs_ethical_gate"]["margin"] == "3.0"
    assert any(isinstance(a, Node) and a.node_executable == "executor_node" for a in actions)
    info = json.loads((tmp_path / "run/run.json").read_text())
    assert info["scenario"]["id"] == "blocked_aisle" and info["scenario"]["expected"]["rules"] == []
    assert info["episode"]["mission"].startswith("robot_a: go to room_e") and info["episode"]["executor"] is True
    # a scenario without actors keeps the world's (no actors_file)
    inc = _includes(_episode_actions(tmp_path / "k", scenario="keep_clear", margin="2.0"))
    assert inc["mrs_sim"]["actors_file"] == "" and inc["mrs_ethical_gate"]["margin"] == "2.0"   # given here wins
