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
def test_episode_world_state_gets_the_actors_and_the_gate_reads_team_state(tmp_path):
    assert "mrs_world_state" not in _includes(_episode_actions(tmp_path / "off"))   # off by default
    inc = _includes(_episode_actions(tmp_path, world="doorway", world_state="true",
                                     actors_file="s2_popin_aisle_bypass"))
    assert set(inc) == {"mrs_sim", "mrs_world_state", "mrs_ethical_gate"}
    ws = inc["mrs_world_state"]
    assert ws["world"] == "doorway" and ws["robots"] == "2" and ws["use_sim_time"] == "true" and ws["episode_id"]
    assert ws["actors_file"] == inc["mrs_sim"]["actors_file"] == "s2_popin_aisle_bypass"
    assert inc["mrs_ethical_gate"]["start_source"] == "team_state"
    info = json.loads((tmp_path / "run/run.json").read_text())
    assert info["episode"]["world_state"] is True and info["gate"] == {"start_source": "team_state"}


@needs_ros
def test_episode_gate_settings_given_here(tmp_path):
    inc = _includes(_episode_actions(tmp_path, world_state="true", start_source="spawns", margin="3.0"))
    assert inc["mrs_ethical_gate"]["start_source"] == "spawns" and inc["mrs_ethical_gate"]["margin"] == "3.0"
    with pytest.raises(RuntimeError, match="needs the world state"):
        _episode_actions(tmp_path / "c", start_source="team_state")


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


# ---- send_mission waiting for /mrs/team_state (episode.launch.py world_state:=true) ----------------
DOMAIN = 87   # its own DDS domain: a simulation running on this machine must not feed these tests


def _sender(**params):
    """send_mission in its own process (its main() owns rclpy), from this source tree."""
    import os
    import subprocess
    import sys

    args = [sys.executable, "-m", "mrs_telemetry.send_mission", "--ros-args"]
    for k, v in {"text": "robot_a: go to room_e.", "wait_for": 0, "keep_alive_s": 0.5, "use_sim_time": False,
                 **params}.items():
        # parameter values are YAML: quote strings ("robot_a: ..." would be a mapping)
        args += ["-p", f"{k}:={json.dumps(v) if isinstance(v, str) else str(v).lower()}"]
    env = {**os.environ, "ROS_DOMAIN_ID": str(DOMAIN),
           "PYTHONPATH": os.pathsep.join([str(HERE.parent), os.environ.get("PYTHONPATH", "")])}
    return subprocess.Popen(args, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def _team_state(*robots):
    from mrs_msgs.msg import TeamState, WorldState
    return TeamState(robots=[WorldState(robot_id=r) for r in robots])


@needs_ros
def test_send_mission_waits_for_a_team_state_with_every_robot():
    from mrs_msgs.msg import TeamState

    from mrs_common import names as N
    from mrs_common.qos import qos_for

    proc = _sender(team_state_robots=2, team_state_timeout_s=30.0)
    rclpy.init(domain_id=DOMAIN)
    try:
        node = rclpy.create_node("test_team_state")
        missions = []
        node.create_subscription(String, N.MISSION, missions.append, qos_for(N.MISSION))
        pub = node.create_publisher(TeamState, N.TEAM_STATE, qos_for(N.TEAM_STATE))

        def publish_for(seconds, msg, until=lambda: False):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not until():
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.2)

        end = time.monotonic() + 10   # until the sender has subscribed
        while pub.get_subscription_count() < 1 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert pub.get_subscription_count() == 1
        publish_for(2.0, _team_state("robot_a"))   # robot_b has no pose yet: not enough
        assert missions == []
        publish_for(10.0, _team_state("robot_a", "robot_b"), until=lambda: bool(missions))
        assert [m.data for m in missions] == ["robot_a: go to room_e."]
        node.destroy_node()
    finally:
        rclpy.try_shutdown()
    out, _ = proc.communicate(timeout=10)
    assert proc.returncode == 0, out
    assert "has all 2 robots" in out


@needs_ros
def test_send_mission_gives_up_without_a_team_state():
    from mrs_telemetry.episode_end import NO_TEAM_STATE

    proc = _sender(team_state_robots=2, team_state_timeout_s=1.0)
    out, _ = proc.communicate(timeout=20)
    assert proc.returncode == NO_TEAM_STATE, out
    assert "the mission was not sent" in out and "mission sent" not in out
