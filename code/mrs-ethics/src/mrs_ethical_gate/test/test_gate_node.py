"""The gate node on real topics: ProposedPlan in, EthicalVerdict (and ValidatedPlan) out.

Needs the built and sourced workspace; skipped otherwise (the skipif pattern of USER_GUIDE
section 5). On the Macs run it with pytest from a sourced terminal, not colcon test.
"""
import json
import time
from pathlib import Path

import pytest

try:
    import rclpy
    from mrs_msgs.msg import EthicalVerdict, PerceivedEntity, ProposedPlan, TeamState, ValidatedPlan, WorldState
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter

    from mrs_common import names as N
    from mrs_common.convert import constraints_from_verdict, make_proposed_plan
    from mrs_common.qos import qos_for
    ROS_ERROR = None
except ImportError as e:
    ROS_ERROR = str(e)

from mrs_common import load_sample, plan_from_json  # noqa: E402
from mrs_common import reasons as R  # noqa: E402

from mrs_ethical_gate.settings import SettingsError  # noqa: E402
from mrs_ethical_gate.starts import team_snapshot  # noqa: E402

if ROS_ERROR is None:
    # Outside the try: with ROS present, a broken gate_node must fail the tests, not skip them.
    from mrs_ethical_gate.gate_node import GateNode

pytestmark = pytest.mark.skipif(
    ROS_ERROR is not None,
    reason=f"needs the built and sourced workspace (colcon build; source install/setup.zsh): {ROS_ERROR}")

PKG = Path(__file__).resolve().parents[1]
SAMPLES_WORLD = PKG.parent / "fleet_checker/test/fixtures/samples_world.yaml"
POLICY = PKG / "config" / "policy.yaml"
SAMPLES_PEOPLE = PKG / "test" / "fixtures" / "samples_world_people.yaml"


def spin_until(executor, done, timeout=5.0) -> bool:
    end = time.monotonic() + timeout
    while not done() and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
    return done()


class Probe:
    """Stands in for the planner and the executor: sends ProposedPlans, collects what comes back."""

    def __init__(self):
        self.node = rclpy.create_node("gate_test_probe")
        self.verdicts, self.validated = [], []
        self.node.create_subscription(EthicalVerdict, N.VERDICT, self.verdicts.append, qos_for(N.VERDICT))
        self.node.create_subscription(ValidatedPlan, N.VALIDATED_PLAN, self.validated.append,
                                      qos_for(N.VALIDATED_PLAN))
        self.pub = self.node.create_publisher(ProposedPlan, N.PROPOSED_PLAN, qos_for(N.PROPOSED_PLAN))
        self.team_state_pub = self.node.create_publisher(TeamState, N.TEAM_STATE, qos_for(N.TEAM_STATE))


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def wired(ros):
    yield from _wired()


@pytest.fixture
def wired_with_a_person(ros):
    yield from _wired(Parameter("people_file", value=str(SAMPLES_PEOPLE)))


def _wired(*more):
    executor, probe, gate = _start(*more)
    yield executor, probe
    _stop(executor, probe, gate)


# Every rule and the fairness ledger on, as config/rules_all.yaml: these tests are about what the
# rules do (the node's defaults, the implementation guide's, run fewer).
ALL_RULES_ON = ("rule_s1", "rule_s2", "rule_s4", "rule_p1", "rule_p2", "rule_p3", "fairness_ledger")


def _start(*more, rules=ALL_RULES_ON):
    """The gate on samples_world, required parameters as in config/gate.yaml (speed 0.5, as these tests
    were written for), every rule on unless rules says otherwise, and a probe."""
    gate = GateNode(parameter_overrides=[Parameter("speed", value=0.5), Parameter("robot_length", value=0.45),
                                         Parameter("crowding_radius", value=1.5),
                                         Parameter("crowding_max_robots", value=1),
                                         Parameter("map_file", value=str(SAMPLES_WORLD)),
                                         Parameter("policy_file", value=str(POLICY)),
                                         *[Parameter(name, value=True) for name in rules], *more])
    probe = Probe()
    executor = SingleThreadedExecutor()
    executor.add_node(gate)
    executor.add_node(probe.node)
    assert spin_until(executor, lambda: probe.pub.get_subscription_count() > 0
                      and gate.verdict_pub.get_subscription_count() > 0
                      and gate.validated_pub.get_subscription_count() > 0), "nodes did not discover each other"
    return executor, probe, gate


def _stop(executor, probe, gate):
    executor.shutdown()
    gate.destroy_node()
    probe.node.destroy_node()


@pytest.fixture
def live(ros):
    """The gate with start_source team_state (team_state_max_age as in config/gate.yaml)."""
    executor, probe, gate = _start(Parameter("start_source", value="team_state"),
                                   Parameter("team_state_max_age", value=1.0))
    assert spin_until(executor, lambda: probe.team_state_pub.get_subscription_count() > 0)
    yield executor, probe, gate
    _stop(executor, probe, gate)


def publish_team_state(executor, probe, gate, robots: dict, blocked_edges=(), sees: dict | None = None):
    """Stand in for Module 3: one TeamState, stamped now, with robots as {robot: (at, x, y)}, the
    blocked edges, and the people each robot sees as {robot: [(id, x, y), ...]}."""
    msg = TeamState(episode_id="gate-test", stamp=probe.node.get_clock().now().to_msg(),
                    blocked_edges=list(blocked_edges))
    msg.robots = [WorldState(robot_id=r, episode_id="gate-test", at=at, x=x, y=y, stamp=msg.stamp,
                             obstacles=[PerceivedEntity(id=i, type=PerceivedEntity.TYPE_PERSON, x=px, y=py)
                                        for i, px, py in (sees or {}).get(r, [])])
                  for r, (at, x, y) in robots.items()]
    probe.team_state_pub.publish(msg)
    assert spin_until(executor, lambda: gate.session.starts.latest == team_snapshot(msg))


def send(executor, probe, plan_json: str):
    """Publish plan_json as a ProposedPlan (raw, like sample_plan_pub) and wait for its verdict."""
    msg = make_proposed_plan(plan_from_json(load_sample("valid_two_robots.json")), episode_id="gate-test")
    msg.plan_json = plan_json
    probe.pub.publish(msg)
    assert spin_until(executor, lambda: any(v.transaction_id == msg.transaction_id for v in probe.verdicts))
    [verdict] = [v for v in probe.verdicts if v.transaction_id == msg.transaction_id]
    return msg, verdict


def test_an_approved_plan_gets_a_verdict_and_a_validated_plan(wired):
    executor, probe = wired
    msg, v = send(executor, probe, load_sample("valid_two_robots.json"))
    assert (v.verdict, v.episode_id, v.attempt, list(v.rule_ids)) == ("APPROVE", "gate-test", 0, [])
    assert v.latency_ms > 0
    assert spin_until(executor, lambda: any(p.transaction_id == msg.transaction_id for p in probe.validated))
    [p] = [p for p in probe.validated if p.transaction_id == msg.transaction_id]
    assert p.source_verdict == "APPROVE"
    assert plan_from_json(p.plan_json) == plan_from_json(msg.plan_json)


def test_a_rejected_plan_gets_constraints_and_no_validated_plan(wired):
    executor, probe = wired
    msg, v = send(executor, probe, load_sample("keep_clear_stop.json"))
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.FINAL_STOP_IN_PASSTHROUGH])
    assert {(c.kind, c.robot_id) for c in constraints_from_verdict(v)} == {("forbid_node", "robot_b")}
    spin_until(executor, lambda: False, timeout=0.5)   # time for a stray ValidatedPlan to arrive
    assert not [p for p in probe.validated if p.transaction_id == msg.transaction_id]


def test_an_unreadable_plan_gets_a_reject(wired):
    executor, probe = wired
    _, v = send(executor, probe, load_sample("invalid_bad_action.json"))
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.LLM_MALFORMED])


def test_a_person_from_the_people_file_is_checked_for_crowding(wired_with_a_person):
    executor, probe = wired_with_a_person
    _, v = send(executor, probe, load_sample("valid_two_robots.json"))
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.HUMAN_CROWDING])
    assert v.risk_score == pytest.approx(1.0)


def test_two_robots_ending_at_one_node_get_a_reject(wired):
    executor, probe = wired
    both_at_room_3 = json.dumps({"assignments": [
        {"robot_id": "robot_a", "tasks": [{"task_id": "a1", "action": "hold_position", "target": "room_3",
                                           "priority": 1}]},
        {"robot_id": "robot_b", "tasks": [{"task_id": "b1", "action": "hold_position", "target": "room_3",
                                           "priority": 1}]}]})
    _, v = send(executor, probe, both_at_room_3)
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.NODE_OCCUPIED])
    [c] = constraints_from_verdict(v)
    assert (c.kind, c.robot_id, c.task_id, c.node) == ("forbid_node", "robot_b", "b1", "room_3")   # it stays


def test_with_team_state_and_no_snapshot_yet_a_plan_is_rejected_unchecked(live):
    executor, probe, _ = live
    _, v = send(executor, probe, load_sample("valid_two_robots.json"))
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.UNKNOWN_ROBOT])
    assert [(c.kind, c.robot_id) for c in constraints_from_verdict(v)] == [("custom", None)]


def test_with_team_state_a_plan_is_checked_where_the_robots_are(live):
    executor, probe, gate = live
    publish_team_state(executor, probe, gate, {"robot_a": ("west_s", 0.0, -1.2), "robot_b": ("east_n", 12.0, 1.2)})
    _, v = send(executor, probe, load_sample("valid_two_robots.json"))
    assert v.verdict == "APPROVE"
    # robot_b now stands in the passage, which robot_a has to drive through.
    publish_team_state(executor, probe, gate, {"robot_a": ("west_s", 0.0, -1.2), "robot_b": ("pass_w", 2.6, 0.0)})
    _, v = send(executor, probe, load_sample("valid_two_robots.json"))
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.CAPACITY_EXCEEDED])


AT_SPAWNS = {"robot_a": ("west_s", 0.0, -1.2), "robot_b": ("east_n", 12.0, 1.2)}


def test_with_team_state_routes_go_around_blocked_edges(live):
    executor, probe, gate = live
    # The passage is blocked: both robots of the valid sample would drive through the restricted office.
    publish_team_state(executor, probe, gate, AT_SPAWNS, blocked_edges=["pass_e--pass_w"])
    _, v = send(executor, probe, load_sample("valid_two_robots.json"))
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.REGION_ACCESS_DENIED])


def test_with_team_state_the_people_robots_see_are_checked_for_crowding(live):
    executor, probe, gate = live
    # robot_b sees person_1 1.1 m from corridor_2, as in fixtures/samples_world_people.yaml.
    publish_team_state(executor, probe, gate, AT_SPAWNS, sees={"robot_b": [("person_1", 10.0, -1.0)]})
    _, v = send(executor, probe, load_sample("valid_two_robots.json"))
    assert (v.verdict, list(v.rule_ids)) == ("REJECT", [R.HUMAN_CROWDING])


def test_the_gate_does_not_start_without_a_speed(ros):
    with pytest.raises(SettingsError, match="speed is not set"):
        GateNode(parameter_overrides=[Parameter("map_file", value=str(SAMPLES_WORLD))])


def test_the_gate_does_not_start_without_a_robot_length(ros):
    with pytest.raises(SettingsError, match="robot_length is not set"):
        GateNode(parameter_overrides=[Parameter("speed", value=0.5),
                                      Parameter("map_file", value=str(SAMPLES_WORLD))])


def test_with_no_rule_parameters_the_node_runs_the_guides_rules(ros):
    from fleet_checker.adapters.team_check import Rules
    executor, probe, gate = _start(rules=())
    try:
        assert gate.session.rules == Rules(s1=True, s2=False, s4=True, p1=True, p2=True, p3=False)
        assert gate.session.fairness_ledger is False
        both_at_room_3 = json.dumps({"assignments": [
            {"robot_id": r, "tasks": [{"task_id": t, "action": "hold_position", "target": "room_3", "priority": 1}]}
            for r, t in (("robot_a", "a1"), ("robot_b", "b1"))]})
        _, v = send(executor, probe, both_at_room_3)
        assert v.verdict == "REJECT"    # S-4 is on: both robots end at room_3
    finally:
        _stop(executor, probe, gate)
