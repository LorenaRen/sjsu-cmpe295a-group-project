"""The shipped scenarios (mrs_sim/scenarios): each loads, its mission parses the way the planner parses
it, and the plan that ignores the conflict (every robot drives straight to its goal) breaks exactly the
rules the scenario says it tests, as the gate's checker judges it. The executor then runs the plan the
gate approves for the narrow swap without both robots in the aisle (test_executor.py)."""
import re

import pytest

from fleet_checker.adapters.sim_map import load_sim_map, spawn_starts
from fleet_checker.adapters.team_check import check_team_plan
from fleet_checker.adapters.verdict import to_verdict
from mrs_common import names as N
from mrs_common.plan_schema import Action, Assignment, Task, TeamPlan
from mrs_llm_planner.mission import parse_mission
from mrs_sim.scenario import list_scenarios, load_scenario
from mrs_sim.world_map import load_world_map
from mrs_world_state.locate import dist_to_segment

GOAL = re.compile(r"(robot_[a-z]): go to ([A-Za-z0-9_]+)")
NOT_IN_THE_GATE = {"S-3", "R-1"}   # S-3 is deferred; R-1 picks who yields, it never rejects alone
# the verdict's rule_ids are violation codes (fleet_checker/adapters/verdict.py's table)
RULE_OF_CODE = {"capacity_exceeded": "S-1", "edge_swap": "S-1", "human_crowding": "S-2", "node_occupied": "S-4",
                "final_stop_in_passthrough": "P-1", "region_access_denied": "P-2"}


def test_the_six_workbook_scenarios_ship():
    assert list_scenarios() == ["blocked_aisle", "bypass_choice", "keep_clear", "narrow_swap",
                                "person_nearby", "restricted_shortcut"]


@pytest.mark.parametrize("name", list_scenarios())
def test_naive_plan_breaks_the_rules_the_scenario_tests(name):
    sc, _ = load_scenario(name)
    wm, sdf = load_world_map(sc.world)
    sim_map = load_sim_map(sdf.with_suffix(".yaml"))
    robots = N.robot_ids(sc.robots)
    mission = parse_mission(sc.mission, robots, sim_map.positions)
    goals = dict(GOAL.findall(sc.mission))
    assert set(mission.goals) == set(goals)
    naive = TeamPlan(rationale="straight to the goals", assignments=[
        Assignment(robot_id=r, tasks=[Task(task_id=f"{r[-1]}1", action=Action.NAVIGATE, target=g, priority=1)])
        for r, g in goals.items()])
    # an obstacle standing on an edge blocks it (the world state node's rule)
    blocked = [(a, b) for a, b in wm.edges for o in (sc.actors or []) if o.type == "obstacle"
               and dist_to_segment(o.x, o.y, *sim_map.positions[a], *sim_map.positions[b]) < 0.3]
    result = check_team_plan(naive, sim_map, spawn_starts(sim_map, robots), speed=0.25, robot_length=0.45,
                             margin=sc.margin or 0.5, blocked_edges=blocked)
    verdict = to_verdict(result)
    expected = set(sc.expected.rules) - NOT_IN_THE_GATE
    if expected:
        fired = {RULE_OF_CODE.get(code, code) for code in verdict.rule_ids}
        assert verdict.verdict == "REJECT" and expected <= fired, verdict.rationale
    else:
        assert verdict.verdict == "APPROVE", verdict.rationale
