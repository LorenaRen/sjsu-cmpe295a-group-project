# Group contributions (rough draft)

A rough summary of who contributed what, both conceptually (ideas, design, writing, coordination) and in code. It is built from the git history, the pull requests and the meeting notes in `meetings/`. It is a starting point, not a final record: each person should correct or add to their own section.

Advisor: Professor Wencen Wu. She proposed the direction (extending her group's prior paper on ethical gating for a single LLM-assisted robot) and guides the project.

## At a glance

| Area | Main contributor(s) |
|---|---|
| Development environment (conda env, initial macOS setup) | Mu Chen |
| Module 1: messages and interfaces (`mrs_msgs`, `mrs_common`) | Mu Chen |
| Module 2: simulation (`mrs_sim`: worlds, robots, people and obstacles) | Shervan Shahparnia, Mu Chen |
| Module 3: world state (`mrs_world_state`) | Shervan Shahparnia |
| Module 4: LLM planner, dialogue between the robots' agents | Mu Chen |
| Module 4: LLM replanner, integrated into the coordinator | Yumeng Ren |
| Module 5: shared checker (`fleet_checker`) and ethical gate (`mrs_ethical_gate`) | Haoran Jiang, with Yumeng Ren (S-1, R-1, P-1 to P-3) |
| Module 6: executor (drives the approved plan; no CBF yet) | Shervan Shahparnia, with fixes from Haoran Jiang |
| Recording and telemetry (`mrs_telemetry`) | Mu Chen, extended by Shervan Shahparnia and Haoran Jiang |
| Checker benchmarks | Haoran Jiang |
| Scenarios and the demo runs | Shervan Shahparnia (six Workbook 2 scenarios), Haoran Jiang (full-chain demo script) |
| Meeting notes, repo organisation | Shervan Shahparnia |
| Advisor scheduling | Mu Chen |

## Mu Chen

Conceptual:
- Refocused the team's initial project idea into the direction we are building now.
- Did the team's initial macOS setup: the conda environment and setup files that got ROS 2 Jazzy and Gazebo running on our Macs (meeting 2026-10-28).
- Did a lot of work on the simulation (`mrs_sim`) alongside Shervan.
- Designed the message interfaces, then extended them for dialogue-based coordination.
- Designed the dialogue planner, where each robot's LLM agent negotiates the team plan. Tuning it to reasonable performance took many test runs.
- Pushed for a bypass loop in the worlds, so the LLM has a real routing choice (2026-10-28).
- Raised the design question of mixing dialogue-based planning with centralized replanning (2026-11-23).
- Organised the advisor meetings (2026-10-02, 2026-12-04).

Code:
- PR #1: messages and interface utilities (Module 1).
- PR #14: interfaces for dialogue coordination.
- PR #23: the basic LLM planner (dialogue, no replanning), and its bug fixes.
- PR #25: the recording module (telemetry, recorder), including its hooks in `mrs_sim`'s launch file.
- PRs #21 and #24: planner documentation.
- Environment updates (`update env and fix bug`).

## Haoran Jiang

Conceptual:
- Designed the shared checker: the plan data model, the rules document (`rules_v1.md`, many versions) and how the gate's verdicts map to REJECT, MODIFY and FALLBACK.
- Designed S-2 (human crowding) and S-4 (node occupancy), including constraints a planner can act on.
- Designed the gate's use of the live world state (start positions, blocked edges and people from `/mrs/team_state`).
- Wrote the literature review chapter of Workbook 2, which the report's Related Works section builds on.

Code:
- PRs #3 and #5 to #12: the shared checker (`fleet_checker`), the Module 5 gate node (`mrs_ethical_gate`), S-2, S-4, the fake planner for testing REJECT and replan without an LLM, and start positions and blocked edges from team_state.
- PRs #15 to #20: incremental rechecks, R-1 yielder lookup, actionable S-4, rule switches.
- PRs #13, #18 and #19: reproducible checker benchmarks and their results.
- PR #31: integration fixes for the demo (a crash fix in the Ollama replanner, a `world_state` option in the episode launch, planner settings, the full-chain `demo/run_demo.sh` script and the run summary).
- Helped fix the executor (Module 6) and the LLM test runs.
- By far the most commits in the repo.

## Yumeng Ren

Conceptual:
- Designed the replanner: after a REJECT, one centralized LLM call proposes a new team plan, using the gate's reasons.
- Worked out how replanning fits the coordinator's protocol alongside Mu's dialogue planner.
- Raised the dialogue vs. centralized question with Mu for the advisor (2026-11-23).

Code:
- Cross-plan conflict detection: S-1 (capacity) and R-1 (who yields), with 18 tests, plus the P-1, P-2 and P-3 policy checks, on Haoran's checker branch (merged in PR #3).
- PR #22: the LLM-based replanner, integrated into the coordinator protocol (169 tests passing at merge).

## Shervan Shahparnia

Conceptual:
- Shared ROS 2 learning resources with the team.
- Designed the simulation worlds around the conflicts we test: a narrow hallway first, then the doorway and aisle-bypass worlds (with a parallel path as a "shortcut" or for a priority robot), people and obstacles.
- Designed the world state module and the six Workbook 2 scenarios (narrow swap, blocked aisle, bypass choice, keep clear, person nearby, restricted shortcut), each with its expected conflict and rules.
- Ran and analysed the real LLM runs (phi3.5, qwen2.5:7b, qwen3.5:9b), with Haoran's help, including the finding that S-4 has to be on to stop a collision in the narrow swap.
- Set up the `meetings/` folder and keeps the meeting notes. Coordinated integration across modules for the demo.

Code:
- PR #2: the Module 2 simulation package (`mrs_sim`).
- PR #26: Module 2 phase 2 (doorway and aisle_bypass worlds, people and obstacle actors).
- PR #27: Module 3, the world state (`mrs_world_state`) and timed actors.
- PR #29 (open): the Module 6 executor (robots drive the approved plan, no CBF yet), the six scenarios as `scenario:=`, and S-4 on.
- PR #28 (closed, superseded by #31): world state in episodes.
- PRs #4 and #30: meeting notes.

## Not yet assigned (295B)

- The CBF safety filter (Module 6, phase 2).
- The baselines (RoboGuard-style guardrail, per-robot governance, SAFER-style central planner, CBS) and the evaluation runs.
