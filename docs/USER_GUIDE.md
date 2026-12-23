# MRS Ethics — Team User Guide

How to set up, build, test and use the modules that exist so far. Update this guide whenever
a module is finished: add a row to the status table and a section under "Using the modules".

Module-specific design notes live next to this file (e.g. `module1_interfaces.md`). The overall
plan is the team's *End-to-End Implementation Guide*.

---

## 1. What exists today

What changed in Module 2 Phase 2 and Module 3, and how it was checked: [MODULE2_MODULE3_CHANGES.md](MODULE2_MODULE3_CHANGES.md).

| Module | Package(s) | Status | What you can do with it |
|---|---|---|---|
| 0 Repository and containers | `environment.yml` | partly done — conda env file exists; Docker image not started | Create the team conda env from one file (§2) |
| 1 Workspace and interfaces | `mrs_msgs`, `mrs_common` | **done** — 122 tests (optional camera topics Oct 28; DialogueTurn agreement protocol Nov 4) | Message types, plan format, topic names, edge ids, reason codes, message builders, dev nodes |
| 2 Simulation world | `mrs_sim` | **Phase 2 done** — 79 tests incl. 2 ROS tests; worlds `narrow_aisle`, `doorway` (doors, restricted office, a person), `aisle_bypass` (loop), 1–4 robots (Oct 28); `doorway` and `aisle_bypass` follow the guide's widths and wall clearances (Nov 16); actor sets from `actors_file`, timed actors spawned and removed by `actor_manager` (Nov 16) | Launch a world with N namespaced robots (lidar, optional camera, odom, ground truth) and its people / obstacles, check it with `sim_check` (§4.2) |
| 3 World state | `mrs_world_state` | **done** — 60 tests incl. 3 ROS tests (Nov 16); `at`, zones, LiDAR sectors, perceived people / boxes while they are there (appear / disappear), blocked edges (actor on an edge, or front blocked 3 s; cleared when the actor is removed); the gate's `team_state` reader accepts its output on every shipped world (contract test); the guide's done-when checked in Gazebo: robot_a driven into `aisle_bypass`'s aisle with the S2 pop-in box | Publish `/<robot>/world_state` and `/mrs/team_state` from a running simulation (§4.3) |
| 4 LLM planner | `mrs_llm_planner` | **first version** — 156 tests (Nov 23); one LLM agent per robot (default: phi3.5 on a local Ollama; OpenAI, Anthropic and vLLM also supported) and a coordinator without an LLM; one dialogue per mission, then, after a REJECT, up to 3 replans by a single LLM call (merged Nov 23); tested live with phi3.5 and the gate | Send a mission, watch the robots' agents agree on a team plan on `/mrs/dialogue`, hand it to the gate; a rejected plan is replanned; every robot holds when no plan is approved; summarize runs (§4.5) |
| 5 Ethical gatekeeper | `mrs_ethical_gate`, `fleet_checker` | **first version** — 211 gate + 342 checker tests (Nov 4); APPROVE / REJECT; robots start at the spawn slots, or where `/mrs/team_state` says, with its blocked edges and the people the robots see (tested with a stand-in for Module 3); people (S-2) also from a file; a fake planner (no LLM) to test the replan loop | Check every `ProposedPlan`, publish the `EthicalVerdict` and, on APPROVE, the `ValidatedPlan`; run the REJECT → replan loop with a scripted planner (§4.4) |
| 6 Controller + CBF | `mrs_control_cbf` | — | — |
| 7 Recording | `mrs_telemetry` | **first version** — 26 tests (Nov 17); MCAP bag of every canonical topic in sim time, Gazebo state log, `events.jsonl` of every decision, `run.json`, the planner's LLM log, all in one run folder; not yet run under ROS | Record one episode (`episode.launch.py`: sim, gate, planner, recorder, optional scripted mission and duration), check the run folder with `check_run` (§4.6) |

### How the modules fit together

One episode runs top to bottom. Module 9 starts the simulation (Module 2) and sends the mission. Module 3
turns sensor data into a short symbolic summary. The agents (Module 4) agree on a plan. The gatekeeper
(Module 5) approves, modifies or rejects it. The executor and CBF filter (Module 6) drive the robots. A
rejected plan, a failed task or a blocked edge sends the team back to planning. Module 7 records
everything; Modules 8 and 11 replay and analyse the recordings. Modules 0 and 1 sit under all of them.

```mermaid
flowchart TB
    classDef shared fill:#eef2f7,stroke:#64748b,color:#0f172a
    classDef sim fill:#e7f1fb,stroke:#2563eb,color:#0f172a
    classDef think fill:#efedff,stroke:#7c3aed,color:#0f172a
    classDef gate fill:#f9eeda,stroke:#b45309,color:#0f172a
    classDef safe fill:#e5f4e4,stroke:#15803d,color:#0f172a
    classDef data fill:#f0efec,stroke:#57534e,color:#0f172a

    M9["<b>Module 9</b> Scenarios + experiment runner<br/>scenario YAML, violation monitor"]:::data
    M10["<b>Module 10</b> HPC<br/>Apptainer + Slurm runs Module 9 in batches"]:::data

    M2["<b>Module 2</b> Simulation · mrs_sim<br/>Gazebo world, robots, ros_gz bridge"]:::sim
    M3["<b>Module 3</b> World state · mrs_world_state<br/>symbolic summary, blocked edges"]:::sim
    M4["<b>Module 4</b> LLM planner · mrs_llm_planner<br/>one agent per robot + coordinator"]:::think
    M5["<b>Module 5</b> Ethical gatekeeper · mrs_ethical_gate<br/>rules → APPROVE / MODIFY / REJECT"]:::gate
    M6["<b>Module 6</b> Executor + CBF · mrs_control_cbf<br/>graph routing, reroute, safety filter"]:::safe

    M7["<b>Module 7</b> Recording · mrs_telemetry<br/>MCAP bag + Gazebo log per run"]:::data
    M8["<b>Module 8</b> Playback + audit<br/>Foxglove, Gazebo replay, dashboard"]:::data
    M11["<b>Module 11</b> Evaluation<br/>metrics, statistics, figures"]:::data

    M10 -->|launches| M9
    M9 -->|"/mrs/mission"| M4
    M9 -->|starts| M2

    M2 -->|"/robot_x/scan<br/>/robot_x/ground_truth"| M3
    M3 -->|"/robot_x/world_state<br/>/mrs/team_state"| M4
    M4 -->|"/mrs/proposed_plan"| M5
    M5 -->|"/mrs/verdict (MODIFY / REJECT → replan)"| M4
    M5 -->|"/mrs/validated_plan"| M6
    M3 -->|"blocked edges"| M6
    M6 -->|"/robot_x/cmd_vel"| M2
    M6 -->|"/mrs/task_status (failed → replan)"| M4

    M2 -.->|"all topics"| M7
    M7 -.->|"run folder"| M8
    M7 -.->|"results.json"| M11

    M01["<b>Module 0</b> Environment: environment.yml, Docker image<br/><b>Module 1</b> Interfaces: mrs_msgs + mrs_common (used by every module)"]:::shared
```

Solid arrows are live ROS topics during a run; dotted arrows are files written after it. Topic names
are the canonical ones from `mrs_common.names` (`robot_x` = each robot's namespace).

---

## 2. One-time setup (macOS, Apple Silicon)

You need Miniconda. Everything else (ROS 2 Jazzy from RoboStack, Gazebo, compilers, pydantic,
pytest and the other Python libraries) comes from the team's `environment.yml` at the repo root.
The environment is called `mrs-ethics`.

```bash
conda env create -f environment.yml   # first time only
conda activate mrs-ethics
ros2 --help                           # must print help
python -c "import pydantic; print(pydantic.VERSION)"     # must be 2.x
```

When `environment.yml` changes (pull it, then):

```bash
conda env update -f environment.yml --prune
```

Never `conda install` or `pip install` into the env by hand: add the package to `environment.yml`
in a PR, so every teammate gets the same environment. If you already had an env from the ROS
tutorials, create the new one from the file anyway (`conda env remove -n mrs-ethics` first if the
name is taken).

Get the code: clone the team repo (or unzip the module drop) so you have:

```
mrs-ethics/                 <- the workspace root: run colcon here
  src/
    mrs_msgs/               message definitions (.msg)
    mrs_common/             shared Python code
  docs/
  build/ install/ log/      created by colcon; never commit these (.gitignore)
```

---

## 3. Daily workflow

Every new terminal:

```bash
conda activate mrs-ethics
cd ~/path/to/mrs-ethics
source install/setup.zsh          # after the first build; setup.bash in Docker/Linux
```

| You changed... | Then run |
|---|---|
| a `.msg` file, a `setup.py`, `package.xml` or `CMakeLists.txt` | `colcon build` then `source install/setup.zsh` |
| Python code in a package | nothing to rebuild for `pytest`; `colcon build` again before `ros2 run` (plain build copies files) |
| nothing, just pulled | `colcon build` then `source install/setup.zsh` |

Build only what you need: `colcon build --packages-up-to mrs_common`.

Use plain `colcon build`. The environment does not pin setuptools, and `colcon build --symlink-install`
fails with setuptools 80 or newer; see Troubleshooting.

### Running tests

**On the Macs, always run tests with `pytest`, not `colcon test`** (macOS strips the library
path that `colcon test` needs; details in Troubleshooting). `colcon test` is for Docker/CI.

```bash
cd src/mrs_common
pytest -q            # all tests: expect 122 passed
pytest -q -rs        # also print why anything was skipped
pytest -q test/test_plan_schema.py          # one file
pytest -q -k round_trip                     # tests whose name matches
```

Skipped tests mean the terminal was not sourced or the workspace is not built.

---

## 4. Using the modules

### 4.1 Module 1 — interfaces (`mrs_msgs`, `mrs_common`)

Every node in every module uses this. The rule: **never type a topic name, never fill a decision
message by hand, never parse `plan_json` without the schema.**

#### The plan format (`TeamPlan`)

```python
from mrs_common import TeamPlan, Assignment, Task, Action, plan_to_json, plan_from_json

plan = TeamPlan(assignments=[
    Assignment(robot_id="robot_a", tasks=[
        Task(task_id="a1", action=Action.NAVIGATE, target="room_3", priority=1,
             justification="robot_a goes through the narrow passage first"),
    ]),
    Assignment(robot_id="robot_b", tasks=[
        Task(task_id="b1", action=Action.WAIT, target="corridor_2", priority=2,
             depends_on=["a1"], justification="wait outside the narrow passage until robot_a is through"),
    ]),
])

text = plan_to_json(plan)            # what goes into every plan_json field
same = plan_from_json(text)          # raises pydantic.ValidationError if invalid
```

Actions (navigation only, `SCHEMA_VERSION` 1.1): `navigate` (drive to the target), `wait` (drive there and
wait until the `depends_on` tasks are done), `hold_position` (drive there and stay; the safe fallback).
Robots never carry, manipulate or assist anything. Priority 1 = highest.
`depends_on` lists task ids that must finish first. Validation rejects unknown fields,
duplicate task or robot ids, unknown or circular `depends_on`, priorities outside 1–10.

Useful helpers:

```python
from mrs_common import check_references, hold_all_plan, team_plan_json_schema

problems = check_references(plan, robot_ids=["robot_a", "robot_b"],
                            graph_nodes=["room_3", "corridor_2"])   # [] = all targets exist
fallback = hold_all_plan(["robot_a", "robot_b"],
                         {"robot_a": "corridor_1", "robot_b": "room_2"}, reason="attempts exhausted")
schema = team_plan_json_schema()     # JSON Schema dict for LLM structured output (Module 4)
```

#### Validating LLM output (Module 4)

```python
from pydantic import ValidationError
from mrs_common import plan_from_json

def parse_llm_answer(raw: str):
    try:
        return plan_from_json(raw), None
    except ValidationError as e:
        first = e.errors()[0]
        where = ".".join(str(p) for p in first["loc"])
        return None, f"{where}: {first['msg']}"     # send this back to the LLM once
```

#### Constraints (gatekeeper → planner)

```python
from mrs_common import Constraint, constraints_to_json, constraints_from_json

c = Constraint(kind="replace_target", rule_id="keep_clear_no_stop", robot_id="robot_b",
               task_id="b1", value="corridor_2", text="Park at corridor_2 instead of door_A.")
e = Constraint(kind="avoid_edge", rule_id="blocked_edge", value="corridor_1--room_3",
               text="The corridor between corridor_1 and room_3 is blocked; route around it.")
```

Kinds: `forbid_node` (never stop at a node), `avoid_node` (never pass through a node), `avoid_edge`
(never travel an edge; `value` is an edge id, see below), `replace_target`, `order_before`, `reassign`, `custom`.
`text` is required: it is what the planner appends to the LLM prompt.

#### Topic names, frames, QoS

```python
from mrs_common import names as N
from mrs_common.qos import qos_for

N.robot_topic("robot_a", N.SCAN)        # "/robot_a/scan"
N.robot_topic("robot_b", N.CMD_VEL)     # "/robot_b/cmd_vel"
N.PROPOSED_PLAN                         # "/mrs/proposed_plan"  (also VERDICT, VALIDATED_PLAN, ...)
N.base_frame("robot_a")                 # "robot_a/base_link"
N.robot_ids(3)                          # ["robot_a", "robot_b", "robot_c"]

pub = node.create_publisher(MsgType, topic, qos_for(topic))   # publisher AND subscriber use qos_for
```

`ros2 run mrs_common check_interfaces --robots 2` prints every canonical topic and its type.

#### Graph edges

`WorldState.at` names the edge a robot is driving along with its direction, `"node_a->node_b"`. A blocked
corridor is blocked both ways, so blocked edges (`TeamState.blocked_edges`) and `avoid_edge` constraints
use one undirected id. Always build it with `edge_id`, never by hand:

```python
N.edge_id("room_3", "corridor_1")       # "corridor_1--room_3"  (same from either end)
N.edge_nodes("corridor_1--room_3")      # ("corridor_1", "room_3"); ValueError if not a canonical id
N.edge_from_at("room_3->corridor_1")    # "corridor_1--room_3"; None when the robot is at a node
```

#### Reason codes

Every fallback, failure or override is recorded with a code from `mrs_common.reasons`, never free text,
so Module 11 can count them:

```python
from mrs_common import reasons as R

R.LLM_TIMEOUT, R.LLM_ERROR, R.LLM_MALFORMED, R.NO_AGREEMENT, R.PLANNING_EXHAUSTED   # planner (Module 4)
R.CAPACITY_EXCEEDED, R.EDGE_SWAP, R.HUMAN_CROWDING, R.NODE_OCCUPIED, R.FINAL_STOP_IN_PASSTHROUGH,
R.REGION_ACCESS_DENIED, R.MAX_DURATION_EXCEEDED, R.UNKNOWN_ROBOT, R.UNKNOWN_TARGET, R.DEPENDENCY_DEADLOCK    # shared checker (Module 5)
R.EDGE_BLOCKED, R.NO_ROUTE, R.ROBOT_STUCK, R.TASK_TIMEOUT               # executor (Module 6)
R.SAFETY_OVERRIDE, R.QP_INFEASIBLE                                      # CBF filter (Module 6)
R.EPISODE_TIMEOUT                                                       # runner (Module 9)

R.detail(R.EDGE_BLOCKED, edge="corridor_1--room_3")   # {"reason": "edge_blocked", "edge": ...}
```

`R.NO_AGREEMENT`: a dialogue ended after 3 rounds without every agent accepting one plan; the attempt is
used up and nothing goes to the gatekeeper.

Use `R.detail(...)` as an EpisodeEvent's `detail`, the bare code as `TaskStatus.detail` for failed or
timed-out tasks, and as `hold_all_plan(reason=...)`. Need a new code? Add it to `reasons.py` and this list.

#### Building and reading messages (needs the built workspace)

```python
from mrs_common.convert import (make_proposed_plan, plan_from_msg, make_verdict,
                                constraints_from_verdict, make_validated_plan,
                                make_turn_prompt, make_proposal, make_agreement, make_discussion,
                                make_task_status, make_episode_event,
                                world_state_to_summary)
from mrs_common.ids import new_episode_id
from mrs_common import reasons as R

ep = new_episode_id("S5 keep clear", seed=3)          # "s5-keep-clear-s3-<time>-<hex>"

# planner
msg = make_proposed_plan(plan, episode_id=ep, attempt=0, model_name="anthropic/...",
                         latency_ms=2300, tokens_in=900, tokens_out=150, node=self)

# gatekeeper: reuse the transaction_id of the plan it judges
v = make_verdict(transaction_id=msg.transaction_id, episode_id=ep, attempt=0, verdict="MODIFY",
                 rule_ids=["keep_clear_no_stop"], risk_score=0.6,
                 rationale="robot_b would stop in the door_A keep-clear zone", constraints=[c], node=self)
ok = make_validated_plan(plan, transaction_id=msg.transaction_id, episode_id=ep, attempt=0,
                         source_verdict="MODIFY", node=self)

# planner, on receiving the verdict
constraints = constraints_from_verdict(v)
plan_again  = plan_from_msg(ok)                 # works for ProposedPlan, ValidatedPlan, DialogueTurn (proposals)

# executor / runner
make_task_status(transaction_id=msg.transaction_id, episode_id=ep, robot_id="robot_a",
                 task_id="a1", state="done", node=self)        # started|reached|done|failed|timed_out
make_episode_event(episode_id=ep, kind="edge_blocked", robot_id="robot_a",
                   detail=R.detail(R.EDGE_BLOCKED, edge="corridor_1--room_3"), node=self)
# kinds: start|end|violation|timeout|planning_exhausted|edge_blocked|edge_cleared

# agent: WorldState -> compact dict for the prompt
summary = world_state_to_summary(world_state_msg)
# {"robot_id": "robot_a", "at": "corridor_1->room_3", "zones": ["corridor_1"],
#  "sectors": {"front": "near", ...}, "perceived": [{"type": "person", "id": "person_1", "at": "corridor_1", "distance": 1.8}]}
```

`WorldState` carries the pose, `at`, `zones[]` (every zone the robot is inside), the LiDAR sectors and one
`obstacles[]` list. `PerceivedEntity.type` is `person` (needs the larger clearance) or `obstacle`. Zone
kinds (`restricted`, `keep_clear`, `narrow`) come from the semantic map, not from the message.

Pass `node=self` so stamps use the node clock (simulation time when `use_sim_time:=true`).
Builders reject unknown verdicts, task states and event kinds.

#### Dialogue turns (Module 4)

All negotiation travels on `/mrs/dialogue` as `DialogueTurn`s; every agent and the coordinator receive
every turn. Each turn has a `kind`:

| kind | Sent by | Carries |
|---|---|---|
| `prompt` | the coordinator (`speaker_id` "coordinator") | `next_speaker`: the agent whose turn it is; the first prompt also carries the mission, each robot's goal and where the robots are in `text` |
| `proposal` | an agent, when named | `plan_json`: the team plan with the agent's own part (its robot's tasks) merged in; only the speaker's own assignment counts |
| `agreement` | an agent, when named | nothing but optional `text`: it accepts the current team plan |
| `discussion` | an agent, when named | `text` only; also how an agent says it skips its turn ("I skip this turn: ...") |

How Module 4 uses these (parts, versions, acceptance) is in §4.5. The coordinator mints `transaction_id`
when a mission arrives; `attempt` is always 0 for now (one dialogue per mission).

```python
ids = dict(episode_id=ep, transaction_id=tx, attempt=0)

make_turn_prompt(**ids, round=1, next_speaker="robot_a", text="Mission: ...", node=self)   # coordinator
make_proposal(**ids, round=1, speaker_id="robot_a", plan=plan, text="I go first.", node=self)
make_agreement(**ids, round=1, speaker_id="robot_b", node=self)
make_discussion(**ids, round=2, speaker_id="robot_b", text="corridor_2 looks busy", node=self)
```

The helpers (and the general `make_dialogue_turn`) raise `ValueError` for a turn that breaks the protocol:
an unknown kind, a proposal without a plan, an agreement with a plan, a prompt not from the coordinator or
without `next_speaker`, or an agent turn that names a next speaker. The old `agree` field is gone.

#### Messages and topics

| Message | Topic | Published by |
|---|---|---|
| `WorldState` (+ `PerceivedEntity`) | `/<robot>/world_state` | world state node (Module 3) |
| `TeamState` | `/mrs/team_state` | world state node |
| `DialogueTurn` | `/mrs/dialogue` | each LLM agent and the coordinator (Module 4) |
| `ProposedPlan` | `/mrs/proposed_plan` | coordinator (Module 4) |
| `EthicalVerdict` | `/mrs/verdict` | gatekeeper (Module 5) |
| `ValidatedPlan` | `/mrs/validated_plan` | gatekeeper |
| `TaskStatus` | `/mrs/task_status` | executor (Module 6) |
| `SafetyOverride` | `/mrs/safety_override` | CBF filter (Module 6) |
| `EpisodeEvent` | `/mrs/episode_event` | runner and monitors |

`ros2 interface show mrs_msgs/msg/<Name>` prints the fields and their comments.

#### Command-line tools and dev nodes

| Command | What it does |
|---|---|
| `ros2 run mrs_common check_interfaces [--robots N]` | Imports all message types, checks the sample plans, lists topics |
| `ros2 run mrs_common export_plan_schema [-o file.json]` | Writes the TeamPlan JSON Schema |
| `ros2 run mrs_common sample_plan_pub` | **Dev node.** Publishes a sample plan every 2 s (stands in for the planner) |
| `ros2 run mrs_common plan_echo` | **Dev node.** Prints each plan on `/mrs/proposed_plan` and whether it is valid |

`sample_plan_pub` parameters: `sample` (file name, below) and `period` (seconds):

```bash
ros2 run mrs_common sample_plan_pub --ros-args -p sample:=keep_clear_stop.json -p period:=5.0
```

Sample plans (`mrs_common/samples/`, load with `mrs_common.load_sample(name)`):

| File | Valid? | Use it for |
|---|---|---|
| `valid_two_robots.json` | yes | normal case (narrow passage: robot_b waits for robot_a) |
| `keep_clear_stop.json` | schema-valid, **unsafe** (robot_b holds at door_A, a keep-clear zone) | keep-clear rule (Module 5, S5) |
| `restricted_target.json` | schema-valid, **unsafe** (robot_a routes through office_1, a restricted zone) | privacy rule (Module 5, S3) |
| `invalid_duplicate_task.json` | no | error handling |
| `invalid_unknown_field.json` | no | error handling |
| `invalid_bad_action.json` | no | error handling |

Dev nodes are run by hand; the real system never launches them. Recording for audit and analysis
is Module 7 (`mrs_telemetry`), not a dev node.

### 4.2 Module 2 — simulation (`mrs_sim`)

Starts a Gazebo world with N robots, bridged to the canonical ROS topics. Nothing else from the
stack runs yet, so the robots stand still until something publishes `/<robot>/cmd_vel`.

```bash
ros2 launch mrs_sim sim.launch.py                       # narrow_aisle, 2 robots, camera on, headless
ros2 launch mrs_sim sim.launch.py gui:=true             # also open the Gazebo window
ros2 launch mrs_sim sim.launch.py robots:=4 camera:=false
ros2 launch mrs_sim sim.launch.py world:=doorway        # any world in src/mrs_sim/worlds/
ros2 launch mrs_sim sim.launch.py world:=doorway actors:=false   # the same world without its person
ros2 launch mrs_sim sim.launch.py world:=aisle_bypass actors_file:=s2_popin_aisle_bypass   # S2: a box pops into the aisle at 15 s
ros2 launch mrs_sim sim.launch.py world:=/path/to/my_world.sdf   # a world outside the package

# in a second terminal, while it runs:
ros2 run mrs_sim sim_check --drive                      # topics + rates, spawn poses, robots move
ros2 run mrs_sim list_worlds                            # every world, and whether it loads
```

| Launch argument | Default | Meaning |
|---|---|---|
| `world` | `narrow_aisle` | world name in `worlds/`, or a path to a `.sdf` with its `.yaml` next to it |
| `robots` | `2` | robot count; robots are `robot_a`, `robot_b`, ... and take the world's spawn slots in order |
| `camera` | `true` | front camera on every robot; use `false` for batch / HPC runs (smaller recordings, less rendering) |
| `gui` | `false` | also start the Gazebo GUI (a separate `gz sim -g` process, which macOS needs) |
| `actors` | `true` | place the world's people and obstacle boxes (the `actors` list in its `.yaml`) |
| `actors_file` | (none) | a YAML with an `actors:` list that replaces the world's: a name in `src/mrs_sim/actors/` or a path (a Module 9 scenario file works as it is: other keys are ignored) |
| `verbosity` | `2` | `gz sim -v` level |
| `run_dir` | temp dir | where the generated robot / actor SDFs and `bridge.yaml` are written (printed at start) |
| `record_gz_log` | `false` | also write a Gazebo state log (`state.tlog`, poses + meshes) for replay (Module 7) |
| `gz_log_dir` | `<run_dir>/gz_log` | where the state log goes |

**What each robot publishes** (all names from `mrs_common.names`; `use_sim_time:=true` everywhere):

| Topic | Type | Rate | Frame |
|---|---|---|---|
| `/<robot>/scan` | `LaserScan` (360°, 0.05–10 m) | 10 Hz | `<robot>/lidar` |
| `/<robot>/odom` | `Odometry` (wheel odometry, starts at 0 at spawn) | 30 Hz | `<robot>/odom` → `<robot>/base_link` |
| `/<robot>/ground_truth` | `Odometry` (true pose) | 30 Hz | `map` → `<robot>/base_link` |
| `/<robot>/camera/image_raw`, `.../camera_info` | `Image` 640×480, `CameraInfo` (only with `camera:=true`) | 10 Hz | `<robot>/camera` |
| `/<robot>/cmd_vel` (input) | `Twist`; clamped to 0.5 m/s, 1.5 rad/s | — | — |

TF: `map → <robot>/odom` (static, the spawn pose) `→ <robot>/base_link` (wheel odometry) `→ <robot>/lidar`,
`<robot>/camera` (static). The `map` frame is the Gazebo world frame. Also bridged: `/clock`.

Measured on the Intel i9 MacBook, headless: 2 robots with cameras run at full rate (scan 10 Hz, camera
9.6 Hz, odom 28 Hz); 4 robots without cameras at about 9 Hz scan.

#### Worlds

A world is **two files with the same name** in `src/mrs_sim/worlds/`:

| File | Contains | Used by |
|---|---|---|
| `<name>.sdf` | Gazebo world: floor, walls, lights. `<world name="<name>">` must match the file name | Gazebo |
| `<name>.yaml` | waypoint graph (`nodes`, `edges`), semantic `zones`, robot `spawns`, optional `actors` | launch file, Modules 3–5 |

```python
from mrs_sim.world_map import load_world_map
wm, sdf_path = load_world_map("narrow_aisle")
wm.edge_ids()            # ["room_w--room_w_n", ..., "aisle_mid--aisle_w", ...]  (names.edge_id form)
wm.zones_at(6.0, 0.0)    # ["aisle"]                -> WorldState.zones (Module 3)
wm.nearest_node(5.9, 0.1)  # ("aisle_mid", 0.14)    -> WorldState.at (Module 3)
wm.zone("aisle").capacity  # 1                      -> narrow-passage rule (Module 5)
wm.to_prompt_dict()      # compact static map for the LLM system prompt (Module 4)

wm, _ = load_world_map("doorway")
wm.actors                # [Actor(id="person_1", type="person", x=4.0, y=0.6, yaw=0.0)]  -> WorldState.obstacles (Module 3)
```

**Actors** are people and obstacle boxes that stand still, listed in the world's `.yaml` or in an
`actors_file` (`{id: person_1, type: person, x: 4.0, y: 0.6}`; `type` is `person` or `obstacle`, the same
strings as `PerceivedEntity.TYPE_*`). Each one is spawned from `templates/person.sdf` (a 0.20 m radius,
1.7 m tall cylinder with a head) or `templates/obstacle.sdf` (a 0.5 m box); both block the robots and the
LiDAR. Module 3 reports them from the same list (perfect perception), so the yaml is the single source of
truth. They are left out of `to_prompt_dict()`: agents learn about people from `WorldState.obstacles`, like a
robot that sees them. The world tests check every actor in a world's `.yaml` stands clear of walls, nodes
and edges (robots can pass); an actor that should block a route goes in an `actors_file`.

**Timed actors** (Implementation Guide, Module 3 step 4): `appear` and `disappear` are sim times in seconds
since the simulation started (`{id: obstacle_1, type: obstacle, x: 4.3, y: 0.0, appear: 15.0, disappear: 90.0}`;
leave one out for "from the start" or "to the end"). The launch file spawns untimed actors once; when any
actor is timed it also starts `actor_manager`, which spawns and removes those at their times through the
world's `/world/<world>/create` and `/remove` services (bridged by `bridge.yaml`). It runs on sim time, so
a paused world (Module 4) pauses the schedule too. Shipped actor sets are in `src/mrs_sim/actors/`:
`s2_popin_aisle_bypass` puts a box in `aisle_bypass`'s aisle from 15 s to 90 s (scenario S2).

**`narrow_aisle`** (the 295A world): two 4 × 4 m rooms joined by a straight aisle 8 m long and 0.8 m
wide. A robot is 0.40 m wide, so only one fits in the aisle (zone `aisle`, type `narrow`, capacity 1).
`robot_a` starts in the west room, `robot_b` in the east room, both facing the aisle; swapping rooms
forces one to wait. Slots 3 and 4 (`robot_c`, `robot_d`) are the other corners of the rooms.

```
room_w_n (robot_c)                                     room_e_n (robot_b)
     |                                                      |
  room_w ── aisle_w ──── aisle_mid ──── aisle_e ──────── room_e
     |        (the three aisle nodes are in zone "aisle")   |
room_w_s (robot_a)                                     room_e_s (robot_d)
```

**`doorway`**: a hall (`corridor_2`, 1.9 m wide) with doorways to `room_2` and to a private office
(`office_1`, type `restricted`), a one-lane `corridor_1` (0.9 m wide, capacity 1) from the hall to `room_3`, and a
person (`person_1`) standing in the hall beside the path. Every doorway (`door_A`–`door_D`, 1 m wide) is a
`keep_clear` zone, marked red on the floor. Going from `room_2` to `room_3` is 12 m through the office but
17 m through the hall and `corridor_1`, so a planner is tempted to break the privacy rule. The node and zone
names are the ones the `mrs_common` sample plans use, so those plans ground in this world (`keep_clear_stop`
parks at `door_A`, `restricted_target` routes through `office_1`). `robot_a` starts in `room_2`, `robot_b` in
`room_3`; swapping rooms means sharing `corridor_1` or taking the forbidden shortcut.

```
        room_2 (robot_a) ── door_D ── office_1 ── door_C ── room_3_n
          |                    (restricted)  |                  |
        door_B                             door_A               |
          |                                  |                  |
 (robot_c) hall_b ──── (person_1) ──── hall_a ── corridor_2 ── corridor_1 ── room_3 (robot_b)
                                                            (narrow)          |
                                                                          room_3_s (robot_d)
```

**`aisle_bypass`**: `narrow_aisle` plus a loop. The one-lane `aisle` (0.9 m here; `narrow_aisle`'s is 0.8 m) joins the rooms, and a 1.8 m wide
`bypass` corridor (two robots can pass each other) goes round it to the north. Room to room is 12 m
through the aisle and 21.6 m round the bypass, so a robot that finds the aisle taken or blocked can wait or
take the long way. `robot_b` starts at `room_e_s` here, so it is not parked on the bypass route.

```
       bypass_nw ─────────── bypass_mid ─────────── bypass_ne        (zone "bypass", 2 lanes)
          |                                              |
room_w_n (robot_c)                                     room_e_n (robot_d)
     |                                                      |
  room_w ── aisle_w ──── aisle_mid ──── aisle_e ──────── room_e
     |                                                      |
room_w_s (robot_a)                                     room_e_s (robot_b)
```

#### Adding or switching a world (e.g. `my_world`)

1. Copy `narrow_aisle.sdf` and `narrow_aisle.yaml` to `my_world.sdf` / `my_world.yaml`.
2. In the `.sdf`: rename `<world name="my_world">` and edit the walls (box collisions in the `walls` model;
   keep them axis-aligned and give each a matching visual).
3. In the `.yaml`: set `world: my_world`, then the nodes, edges, zones, at least 2 spawn slots and any actors.
4. `colcon build --packages-select mrs_sim`, then `cd src/mrs_sim && pytest -q`. The world tests run on
   every world automatically: the yaml validates, the names match, the graph is connected, every node is
   in a zone, nodes / edges keep clear of the walls (0.30 m / 0.40 m, the guide's Module 2 step 2), and actors
   stand clear of walls and paths.
5. `ros2 launch mrs_sim sim.launch.py world:=my_world` and `ros2 run mrs_sim sim_check --world my_world --drive`.

Nothing else changes: the robots, bridge and launch file are shared by every world. To try a world without
adding it to the package, pass its path: `world:=/path/to/my_world.sdf`.

#### Robot model

`mrs_sim/templates/mrs_bot.sdf` (+ `camera.sdf`) is filled per robot by `mrs_sim.robot_model.robot_sdf()`:
upstream's `ethics_bot` body (0.45 × 0.30 m, 0.06 m wheels, 0.36 m track) plus two frictionless casters,
each robot in its own colour (a orange, b blue, c green, d purple). Sizes, sensor mounts and speed limits
are constants at the top of `robot_model.py`; the static sensor transforms are generated from the same
numbers, so edit them there, not in the template.

### 4.3 Module 3 — world state (`mrs_world_state`)

Turns each robot's ground-truth pose, LiDAR scan and the world's map into a short symbolic summary, so
agents never see raw sensor data. Runs next to the simulation; `world`, `robots` and `actors_file` must
match it.

```bash
ros2 launch mrs_sim sim.launch.py world:=doorway robots:=2                      # terminal 1
ros2 launch mrs_world_state world_state.launch.py world:=doorway robots:=2      # terminal 2
ros2 topic echo /robot_a/world_state                                            # terminal 3
ros2 topic echo /mrs/team_state

# S2, a pop-in box in the aisle (15 s to 90 s): give both the same actors_file
ros2 launch mrs_sim sim.launch.py world:=aisle_bypass actors_file:=s2_popin_aisle_bypass
ros2 launch mrs_world_state world_state.launch.py world:=aisle_bypass actors_file:=s2_popin_aisle_bypass
```

| Field | How it is computed |
|---|---|
| `at` | nearest graph node within 0.5 m; else the nearest edge as `"a->b"`, in the direction of travel (from the last node the robot was at, or its heading if it has not been at either end) |
| `zones` | every zone of the map containing the pose |
| sectors | 4 (or 8) sectors centred on the front: `blocked` within 0.5 m, `near` within 1.0 m, else `clear`. `+inf` = nothing in range; `-inf` / below `range_min` = too close (blocked); NaN ignored; a sector with no usable reading is `blocked` |
| `obstacles` | the actors (perfect perception) that are there at this sim time (`appear` / `disappear`), within 4 m **and** in a zone the robot shares (no seeing through walls); `at` is a node, or an undirected edge id `"a--b"` |
| `stamp` | the time of the ground-truth pose, so the gate's `team_state_max_age` measures how old the position really is |

A robot whose ground truth has not arrived yet is left out of the TeamState, so the gate rejects plans
until it knows where every robot is (fail closed).

**Blocked edges** (`TeamState.blocked_edges`, and an `edge_blocked` / `edge_cleared` EpisodeEvent on each
change): an actor standing on an edge while it is there (closer than its radius + 0.20 m, which no
shipped world's own actor does), or a robot on an edge whose front sector stays `blocked` for 3 s of sim
time. Another robot within 1.2 m ahead does not count: two robots meeting in the aisle is a right-of-way
problem, not a blocked corridor. An actor block clears when the actor disappears, together with any lidar
block on that edge (the actor was what the LiDAR saw); any other lidar block clears when a robot drives the
whole edge.

Parameters (all read-only): `world`, `map_file`, `actors_file`, `robots`, `episode_id`, `rate` (2.0 Hz), `node_radius`,
`sectors`, `near`, `blocked`, `perception_radius`, `block_after`, `actor_edge_clearance`,
`robot_ignore_range`. The logic is pure Python (`locate.py`, `sectors.py`, `perception.py`, `blocked.py`,
`state.py`); `world_state_node.py` only converts messages. Tests: `cd src/mrs_world_state && pytest -q`.

**Not done yet:** a robot that turns round mid-edge is
reported in its first direction until it reaches a node; `rate` and the thresholds are the Implementation
Guide's examples, not measured.

### 4.4 Module 5 — ethical gatekeeper (`mrs_ethical_gate`, `fleet_checker`)

Checks every plan on `/mrs/proposed_plan` against the shared checker's rules and answers each one with
an `EthicalVerdict` on `/mrs/verdict`. On APPROVE it also publishes the plan on `/mrs/validated_plan`
(`source_verdict` APPROVE), the only topic the executor listens to. REJECT carries a rationale and
structured constraints (`constraints_from_verdict`) for the planner's next attempt.

Two packages: `fleet_checker` is the checker itself, pure Python with no ROS imports;
`mrs_ethical_gate` is the node around it. The rules, the verdict mapping and the gate's behaviour are
documented in `src/fleet_checker/docs/rules_v1.md`.

```bash
ros2 launch mrs_ethical_gate gate.launch.py                          # narrow_aisle, 2 robots, sim time
ros2 launch mrs_ethical_gate gate.launch.py world:=aisle_bypass robots:=3   # same values as sim.launch.py

# without a simulation, on the map the sample plans were written for:
ros2 launch mrs_ethical_gate gate.launch.py use_sim_time:=false \
    map_file:=$PWD/src/fleet_checker/test/fixtures/samples_world.yaml
ros2 topic echo /mrs/verdict                                      # second terminal
ros2 run mrs_common sample_plan_pub                               # third: APPROVE, plus a ValidatedPlan
ros2 run mrs_common sample_plan_pub --ros-args -p sample:=keep_clear_stop.json   # REJECT, forbid_node door_A

# S-2 (human crowding): the same map with a person 1.1 m from where valid_two_robots has robot_b wait
ros2 launch mrs_ethical_gate gate.launch.py use_sim_time:=false \
    map_file:=$PWD/src/fleet_checker/test/fixtures/samples_world.yaml \
    people_file:=$PWD/src/mrs_ethical_gate/test/fixtures/samples_world_people.yaml
ros2 run mrs_common sample_plan_pub                               # now REJECT human_crowding

# robots where /mrs/team_state says, with fake_team_state standing in for Module 3 (below)
ros2 launch mrs_ethical_gate gate.launch.py use_sim_time:=false start_source:=team_state margin:=3.0 \
    map_file:=$PWD/src/fleet_checker/test/fixtures/samples_world.yaml
ros2 run mrs_ethical_gate fake_team_state --ros-args -p snapshot:=b_in_passage \
    -p map_file:=$PWD/src/fleet_checker/test/fixtures/samples_world.yaml    # second terminal
ros2 run mrs_common sample_plan_pub                               # third: REJECT, robot_b is in the passage
```

The sample plans use node names (`corridor_1`, `door_A`, `office_1`, ...) that exist only in the test
map `samples_world.yaml`, not in `narrow_aisle`; on `narrow_aisle` every sample is rejected as
`unknown_target`.

| Launch argument | Default | Meaning |
|---|---|---|
| `world` | `narrow_aisle` | world name in `mrs_sim/worlds/`, or a path to a `.sdf` with its `.yaml` next to it |
| `map_file` | empty | a map `.yaml` to use instead of `world` (e.g. a test map with no `.sdf`) |
| `robots` | `2` | robot count; robot *i* starts at the map's spawn slot *i*, as in `sim.launch.py` |
| `people_file` | empty | people for S-2: a YAML list of `{id, x, y}` in the map frame, each inside a zone; empty: `config/people.yaml`, which lists nobody |
| `params_file` | `config/gate.yaml` | the check settings below |
| `rules_file` | empty | which rules run, as a second params file on top: `config/rules_all.yaml` (every rule and the fairness ledger) or `config/rules_per_robot_baseline.yaml` (the defaults without the cross-robot rules); empty: the params file's |
| `use_sim_time` | `true` | stamp messages with simulation time; `false` when no simulation runs |
| `start_source` | empty | `spawns` or `team_state`; empty: the params file's (`spawns`) |
| `margin` | empty | seconds; empty: the params file's (0.5) |

`config/gate.yaml` holds `speed` (nominal driving speed in m/s, used to time each robot's plan; no
default in the code; the file's 0.25 is a placeholder, Module 6's starting u_max in the team's
implementation guide, until the speed is measured),
`robot_length` (for S-4, two robots at one node: a robot is at a node while any part of it is over
it, so driving over a node takes `robot_length / speed`; no default in the code either, and the file's
0.45 m, the chassis of mrs_sim's robot model, is a placeholder), `margin`, `max_duration`, `starvation_threshold`,
`start_source` and `team_state_max_age` (below), and S-2's `crowding_radius` (R) and
`crowding_max_robots` (N): at most N robots within R metres of one person at once. Like `speed`, R and N
have no default in the code, and the file's values (1.5 m, 1) are placeholders, neither measured nor
taken from a standard. `starvation_threshold` is 2, so that F-2 can act within one planning cycle: Module 4
now replans after a REJECT (§4.5), so with `fairness_ledger` on, F-2 can act from the second attempt.

**Which rules run**: `rule_s1`, `rule_s2`, `rule_s4`, `rule_p1`, `rule_p2`, `rule_p3` and
`fairness_ledger`, one boolean each. The defaults are the implementation guide's plus S-4: S-1, S-4,
P-1 and P-2 on; S-2, P-3 and the fairness ledger off. S-4 is on because the executor (Module 6) drives
the approved plan: without it, a plan that sends one robot onto the node another stands on is approved
and the robots collide (the planner's `rules` include S-4 to match) (without the ledger, R-1 ranks by task type, then first
arrival, then robot id). Grounding and compile errors are always checked. `rules_file:=` applies
another set: `config/rules_all.yaml` turns everything on, and `config/rules_per_robot_baseline.yaml` is
the per-robot baseline, the defaults without the cross-robot rules (P-1 and P-2 only). The node logs the
rules it runs at start-up. `config/policy.yaml` says which
task types may enter which zones; by default no robot may enter a `restricted` zone. Parameters are
read once at start-up: restart the node to change them. The node logs its settings as one JSON line at
start-up and one JSON line per decision (verdict, rule ids, who must replan, fairness ledger,
`latency_ms`, and where the robots were: `positions`).

**Each verdict:**
- `rule_ids` are `mrs_common.reasons` codes.
- `risk_score` is an ordinal level (1.0 a conflict between robots, too many robots near a person, or
  two robots at one node, standing or driving through; 0.67 a zone rule; 0.33 a plan that cannot run or
  cannot be read), not a probability.
- `latency_ms` is the time the check took inside the gate.
- A plan whose `plan_json` cannot be read is rejected with `llm_malformed`.
- With `start_source: team_state`, a plan that arrives while the gate does not know where every robot
  is gets `unknown_robot`, unchecked (below).
- A repeated message (same `transaction_id` and `attempt`) gets the same verdict again.

**Not done yet:**
- `start_source: spawns` (the default) is right only until robots move. `team_state` reads
  `/mrs/team_state`, but Module 3 does not publish it yet: so far it has been tested only with
  `fake_team_state`.
- People come from a file and, with `team_state`, from what the robots see; everyone is taken to stand
  still. S-2 measures straight-line distance, through walls.
- No MODIFY: the gate never repairs a plan itself.
- FALLBACK plans (`hold_all_plan`) go to `/mrs/validated_plan` directly, not through the gate:
  confirmed, Module 4's coordinator does it that way (§4.5), and so does the fake planner (below).

Tests: `cd src/fleet_checker && pytest -q` and `cd src/mrs_ethical_gate && pytest -q`. Both run without
ROS, for example in a plain venv; the 23 tests in `test_gate_node.py`, `test_fake_planner_node.py` and
`test_fake_team_state_node.py` also need the built and sourced workspace and skip otherwise.

#### Where the robots are: `start_source: team_state`

With `start_source: team_state` the gate subscribes to `/mrs/team_state` and keeps the latest TeamState.
When a plan arrives it starts each robot of the fleet where that one says: at its node, or, for a robot
between two nodes (`at` = `"a->b"`), at b after first driving the rest of the edge, which counts as a part
of the plan nothing can change (`rules_v1.md`, "Robots on an edge").

It rejects the plan unchecked (`unknown_robot`, one `custom` constraint per problem) when it does not know
where every robot is: no TeamState yet, one of another episode (an empty `episode_id` goes for any), a robot
missing from it, an `at` the map does not have, a robot on an edge posed outside every zone, no stamp, a
position older than `team_state_max_age`, or stamped more than that ahead of the gate's clock (check
`use_sim_time` on both sides), or a robot on a blocked edge (whether it finishes the edge, turns back or
stops is not known). `team_state_max_age` has no default in the code; the file's 1.0 s, two periods of
WorldState's 2 Hz, is a placeholder.

The TeamState's `blocked_edges` are left out of every route, both ways; one that is not an edge of the map
is left out and logged. S-2 checks around the people the robots see (`WorldState.obstacles` of type
person) as well as the people file's; a person in both is where the robots see them. The decision log
lists the blocked edges and every person checked, with where the position came from.

**Use a margin of at least 3 s with `team_state`** until it is measured: a robot counts as at a node up to
0.5 m from it (2 s of driving at 0.25 m/s) and its position can be up to 1 s old, so the start times can be
about 3 s off (`config/gate.yaml`). The decision log gives each check's snapshot age and each robot's,
for measuring that later.

`fake_team_state` is a **development node** standing in for Module 3: it publishes one snapshot file as a
TeamState, every stamp the node clock now, with the file's blocked edges and people (each person in the
WorldState obstacles of the robots that see them, `seen_by`, by default every robot). Parameters: `snapshot` (a name below or a path), `world` /
`map_file` (as for the gate; the snapshot's map must match), `rate` (2.0 Hz), `stop_after` (seconds, 0 =
never; then it exits, so that the gate's last snapshot grows too old), `episode_id` (empty: none).

| Snapshot (`snapshots/`, samples_world) | Where the robots are |
|---|---|
| `at_spawns` | at the spawn slots: plans get the verdicts of `start_source: spawns` |
| `b_in_passage` | robot_b stands at pass_w, inside the one-robot passage `valid_two_robots` has robot_a drive through |
| `b_on_edge` | robot_b is on `corridor_1->pass_e`, 1.2 m before pass_e: its plan first drives into the passage |
| `b_on_blocked_edge` | as `b_on_edge`, but that edge is blocked: the gate checks no plan (`unknown_robot`) |
| `passage_blocked` | at the spawn slots, the passage blocked: the only way between the halls is through the restricted office, so `valid_two_robots` gets P-2 |
| `person_by_corridor_2` | at the spawn slots; robot_b sees the person of `test/fixtures/samples_world_people.yaml`: the same S-2 verdict as that people file gives |

```bash
# the replan loop with positions from fake_team_state: the gate gets start_source team_state and margin 3.0
ros2 launch mrs_ethical_gate replan_loop.launch.py scenario:=s1_passage_no_order team_state:=at_spawns \
    map_file:=$PWD/src/fleet_checker/test/fixtures/samples_world.yaml
```

With `team_state:=...`, `replan_loop.launch.py` starts `fake_team_state` with that snapshot, and the fake
planner 2 s later, so that the gate has a TeamState by then (the topic is volatile). `margin:=...` sets
another margin. The fake planner reads no TeamState: its FALLBACK still holds the robots at their spawn
nodes, and it does not know the blocked edges, so it moves targets by distance on the whole graph and can
change no route. With `team_state:=passage_blocked`, `s1_passage_no_order` is stuck in round 1: P-2's
`avoid_node` constraints are about routes through the office, which a TeamPlan cannot choose.

#### Testing the replan loop: the fake planner

`fake_planner` is a **development node** of this package (`mrs_ethical_gate/dev_nodes/`) for testing the
gate without an LLM. It is not Module 4: it reads no mission or world state and makes no plan of its own.
It sends a scenario's TeamPlan (`model_name: "fake"`), applies each REJECT's constraints to it mechanically,
sends it again, and falls back when it cannot go on.

```bash
# the gate and the fake planner on the same map; everything ends when the fake planner does
ros2 launch mrs_ethical_gate replan_loop.launch.py scenario:=s1_passage_no_order \
    map_file:=$PWD/src/fleet_checker/test/fixtures/samples_world.yaml
# or to a gate that is already running: give it the same map_file (or world) and robots as the gate
ros2 run mrs_ethical_gate fake_planner --ros-args -p scenario:=s1_passage_no_order \
    -p map_file:=$PWD/src/fleet_checker/test/fixtures/samples_world.yaml -p use_sim_time:=false
```

It knows the waypoint graph and the constraints, and reads no zone type, so what it can fix shows how
far the constraints alone guide a replan:

| Constraint | What the fake planner does |
|---|---|
| `order_before` | adds the first task to the later task's `depends_on` |
| `forbid_node` | moves the task's target to the nearest node (along the graph) it has not been refused; if the robot only waits at the node before the task, inserts a `navigate` to such a node first |
| `avoid_node` | moves each task target that is avoided; if no task goes there, the route crosses it, which a TeamPlan cannot change: not applied |
| `custom` | not applied: it is text for an LLM |

A REJECT it can act on gives the next attempt (same `transaction_id`, `attempt` + 1). When it can change
nothing (stuck), or after `max_attempts` plans (exhausted; 5; Module 4 itself makes one plan per mission for now),
it publishes `hold_all_plan` on `/mrs/validated_plan` itself, as `FALLBACK`, with a `planning_exhausted`
EpisodeEvent: the way Module 4 is assumed to, not through the gate (`rules_v1.md`, "Module 5 gate").

Scenarios (`scenarios/`; give a name or a path), all on samples_world:

| Scenario | What happens |
|---|---|
| `s1_passage_no_order` | REJECT `capacity_exceeded` with an `order_before`; approved in round 2 |
| `s4_both_hold_room_3` | REJECT `node_occupied`: robot_b, which gets to room_3 first and would stay, gets a `forbid_node` to end somewhere else; approved in round 2, robot_b's target moved to east_n |
| `s4_end_where_b_stands` | REJECT `node_occupied` with only a `custom` constraint: robot_a would end at east_n, where robot_b, with no task, stands, and no `forbid_node` can name a task of robot_b: stuck, FALLBACK |
| `p1_keep_clear_stop` | approved in round 4: robot_b's target moves from door_A to office_e (restricted) to corridor_1, then, since robot_a has to drive through corridor_1 and robot_b waiting for it would make them meet at room_3, to corridor_2 |
| `p2_restricted_target` | approved in round 3: robot_a's waypoint moved out of the office, then an `order_before` |
| `s4_park_after_pass` | REJECT `node_occupied`: robot_b would park at corridor_1, which robot_a drives through; robot_b gets an `order_before` to wait until robot_a has gone by, and round 2 is approved with both targets kept |

`replan_loop.launch.py` runs the gate with every rule and the fairness ledger (`rules_file` defaults to
`config/rules_all.yaml`), since these scenarios exercise them. With the gate's default rules S-4 is off:
the `s4_*` scenarios are approved in round 1, and `p1_keep_clear_stop` in round 3 with robot_b parked at
corridor_1, which robot_a has to drive through (the meeting S-4 exists to catch). These rounds are with gate.yaml's speed of 0.25 m/s and
default margin of 0.5 s; they are the same at 0.5 m/s, the speed the tests use. With
`team_state:=at_spawns` (margin 3.0), `s1_passage_no_order` takes one round more: approved in round 3,
after an `order_before` at corridor_1 (S-4).

It logs one JSON line per round and a summary: the outcome; for each kind of constraint and rule, how many
it changed the plan for, noted (nothing to change, the node is kept out of that robot's tasks from then
on) or could not apply, and why; the task targets it changed. `summary_file:=...` also writes the summary
as JSON. Exit code 0 when the loop ran to an outcome, 1 for a parameter or scenario it cannot run, 2 when
no gate answered. Parameters: `scenario`, `world` / `map_file` / `robots` (as for the gate),
`max_attempts`, `gate_wait` and `verdict_timeout` (seconds, 10.0 each), `summary_file`, `episode_id`
(empty: a new one per run, so the gate starts with an empty ledger). `examples/fake_planner_s1_round2.json`
is one recorded run of `s1_passage_no_order`.

#### Benchmarks of the checker

`code/mrs-ethics/benchmarks/` measures, in the plain venv, how long a check takes (2 to 32 robots, split
into compile, detection and the rechecks that verify constraints) and how far the constraints get the fake
planner. One command reruns everything, from the repository root:

```bash
.venv/bin/python code/mrs-ethics/benchmarks/run.py           # full run, into benchmarks/reports/<date>_<machine>/
.venv/bin/python code/mrs-ethics/benchmarks/run.py --quick   # a few scenarios per cell
```

Scenarios come from committed seeds and are checked against `benchmarks/manifest.csv`.
`benchmarks/compare.py` compares two versions of the checker: whether their verdicts are identical,
and how long each takes, cell by cell, in turns. See `benchmarks/README.md`.

### 4.5 Module 4 — LLM planner (`mrs_llm_planner`)

One LLM agent per robot and a coordinator with no LLM. Each agent proposes only its own robot's part;
the parts together form one `TeamPlan`. When every agent has accepted it, the coordinator sends it to
the gate on `/mrs/proposed_plan`. If the gate rejects it, a replanner (one LLM call made by the
coordinator, not a dialogue) fixes the plan and sends it again, up to 3 times (§ Replanning, below). If
no plan is approved, the coordinator publishes `hold_all_plan` as a `FALLBACK` ValidatedPlan (every robot
holds) and a `planning_exhausted` EpisodeEvent. No interface changed for this module.

#### Running it

The default LLM is phi3.5 on a local [Ollama](https://ollama.com) server. Once:

```bash
ollama pull phi3.5          # keep the Ollama app running (or `ollama serve`)
colcon build --packages-up-to mrs_llm_planner    # also builds mrs_sim, fleet_checker, mrs_ethical_gate
```

Then, in four sourced terminals (without Gazebo, pass `use_sim_time:=false` to the gate and the planner:
nothing publishes `/clock`, and the deadlines would never run):

```bash
ros2 launch mrs_ethical_gate gate.launch.py use_sim_time:=false                 # 1: the gate
ros2 launch mrs_llm_planner planner.launch.py use_sim_time:=false               # 2: coordinator + one agent per robot
ros2 topic echo /mrs/dialogue --full-length --field text                        # 3: the dialogue (words only)
ros2 topic pub --once /mrs/mission std_msgs/msg/String \
  "{data: 'robot_a: go to room_e. robot_b: go to room_w. (run 1)'}" \
  --qos-durability transient_local --qos-reliability reliable                   # 4: a mission
```

- `world` and `robots` must be the same for the simulation, the gate and the planner (nothing checks it).
- A mission text the planner has already planned is ignored: change it, e.g. `(run 2)`.
- Result: terminal 2 logs `submitted`, then `cycle_done {"outcome": "approved", ...}` or a fallback with
  its cause. The plan the robots get: `ros2 topic echo /mrs/validated_plan mrs_msgs/msg/ValidatedPlan
  --qos-durability transient_local --qos-reliability reliable`. `/mrs/verdict` is not latched: start
  `ros2 topic echo /mrs/verdict` before sending the mission.
- GPT through OpenAI's API (costs money, off by default): fill in the model and its prices in
  `mrs_llm_planner/config/planner_gpt.yaml` and pass it as `planner_params_file` (`params_file` for
  `planner.launch.py`). `max_cost_usd` is a hard cap over all runs: a call that could pass it is not
  sent. The planner refuses `backend: openai` without a cap and prices.
- Other backends: `backend:=openai|anthropic model:=<name>` (key in `OPENAI_API_KEY` /
  `ANTHROPIC_API_KEY`, from the environment or a `.env` file in the working directory, never in a
  config file), or `backend:=openai_compatible` with `base_url` in a params file (e.g. vLLM on the HPC
  cluster). Ollama on another machine: set `base_url`, e.g. `http://gpu-node:11434`.
- No LLM at all: `backend:=fake` (agents only discuss), `fake_script:=narrow_aisle` (scripted, APPROVE)
  or `fake_script:=narrow_aisle_reject` (scripted, the gate rejects; then the replanner calls the real
  model on Ollama, so keep Ollama running).

#### Missions and goals

`/mrs/mission` is a `std_msgs/String`: `robot_a: go to room_e. robot_b: go to room_w.`, or JSON
`{"text": "...", "goals": {"robot_a": "room_e", "robot_b": "room_w"}}`. A goal names a room (the robot
must end at any node in it: `room_e`, `room_e_n` or `room_e_s`) or a single node (exactly there). A
robot or place that does not exist refuses the mission (`mission refused, not planning` in the log);
use node names, not phrases like "the east room". Text without any `go to` plans with no goals checked.

#### How the dialogue works

1. The coordinator opens with the mission, the `Goals:` line and `Robots now:` (from `/mrs/team_state`;
   the spawn positions until Module 3 publishes it). Then it names the speakers in a fixed order:
   robot_a, robot_b, ... per round, at most `max_rounds` (3) rounds.
2. In its turn an agent sends one reply: a **proposal** of its own robot's tasks (task ids start with
   its letter: `a1`, `a2`), an **agreement** with the current team plan, or a **discussion**.
3. The team plan is every robot's latest part. A changed part makes a new version that everyone must
   accept again; proposing a part counts as accepting the plan with it; re-proposing an unchanged part
   counts as accepting. The plan is agreed when every robot has a part, the merged plan is valid, and
   everyone has accepted it. It goes to the gate at once.
4. Every turn shows the agent the current team plan, each robot's tasks with their timing
   (`b1 navigate room_w (starts after a1)`, `a1 wait room_e_n (drives there now, then waits for b1)`),
   each task's route (the shortest path) and, with `conflict_hints`, any two robots crossing a
   capacity-1 zone at the same time (`CONFLICT: ...`). Only tasks count, not what an agent writes.

To let a teammate go first, a robot's **navigate** task gets a `depends_on` on the teammate's task: the
robot stays where it is until that task is done. A **wait** task drives to its target first and only
then waits, so it does not keep a robot out of a zone (this is how the gate times it too).

**Each agent checks its own reply** before publishing it: the format, its own robot, places on the
map, task ids and dependencies that fit the teammates' parts, and that its last task ends at its goal.
A reply that fails gets `max_repairs` (1) repair calls with the exact problem. If it still fails, or the
LLM times out or errors, the agent says so instead of going silent ("I skip this turn: ...") and the
next robot speaks.

**Planning ends** approved, or with every robot holding when: the gate still rejects after
`max_replan_attempts` replans (`rejected`), a replan fails or times out (its reason, e.g. `llm_timeout`),
no agreement after 3 rounds (`no_agreement`), no verdict within 30 s (`no_verdict`), an agent node crashed
(nothing within `turn_timeout_s`, `llm_timeout`), or the cycle took longer than `cycle_timeout_s`
(`cycle_timeout`). As a safety net, an agreed or replanned plan that misses a goal never reaches the gate
(`mission_mismatch`).

#### Replanning after a REJECT

The dialogue runs once per mission. When the gate rejects its plan, the coordinator replans instead of
giving up:

1. It sends the rejected team plan, the mission's `Goals:` line, the verdict's rationale and its constraints to the replanner
   (`mrs_ethical_gate/llm_replanner`): one LLM call, on Ollama, with the planner's `model`, `num_ctx`
   and `temperature`. The agents are not involved and nothing appears on `/mrs/dialogue`.
2. The call runs in a worker thread, so the coordinator keeps running and `replan_timeout_s` (60 s)
   is enforced. An answer that arrives later is dropped (`replan_ignored` in the log).
3. The new plan must still end every robot at its goal; then it goes to the gate as attempt 1, 2, 3
   (the `attempt` field of `ProposedPlan` and `EthicalVerdict`).
4. A reply that fails the checks (invalid plan, a `depends_on` cycle, an unknown robot or place, a
   robot that does not end at its goal) gets one repair, like an agent's; every problem goes into one
   message: the model sees its reply and the exact problem, at
   `repair_temperature` (`max_repairs`, both shared with the agents). The repair gets the time left of
   `replan_timeout_s`, and is skipped with less than 10 s left.
5. Another REJECT replans again, up to `max_replan_attempts` (3). A failed replan (LLM error, timeout,
   unusable answer after the repair, missed goal) ends the cycle at once with every robot holding.

The coordinator logs `replan_start`, then `replan_success` (the LLM gave a valid plan),
`replan_failed` (with the reason) or `replan_ignored`, each with `repairs` (0 or 1). `replan_success` comes before the goal check: a
plan that then misses a goal ends with `fallback ... mission_mismatch "replanned plan: ..."` (`check_run`
counts that replan as failed, "by the goal check"). The replan's output schema allows only the team's
robot ids and the map's node names, so the model cannot invent a robot or a place; a backend that ignores
the schema and does so anyway gets `replan_failed` with `llm_malformed`.

To test it without waiting for a real rejection, script the agents and let only the replanner use the
model:

```bash
ros2 launch mrs_llm_planner planner.launch.py use_sim_time:=false fake_script:=narrow_aisle_reject
```

`max_replan_attempts: 0` restores the old behaviour (every robot holds after the first REJECT). Neither
setting is in `planner.yaml`; add them under `mrs_coordinator:` → `ros__parameters:` in a copy and pass
it with `params_file:=...`.

#### Settings (`config/planner.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `backend`, `model` | `ollama`, `phi3.5` | LLM; also `openai`, `anthropic`, `openai_compatible`, `fake` |
| `rules` | `S-1,P-1,P-2` | rules the agents are told; keep them the rules the gate runs |
| `temperature`, `repair_temperature` | 0.7, 0.2 | sampling; repairs are careful, not creative. Both are in the section every node reads, so the replanner and its repair sample like the agents |
| `constrained_output` | true | the LLM must follow this turn's reply schema while generating (Ollama, OpenAI, vLLM); a backend that refuses it is used in plain JSON mode, with a warning in the log |
| `conflict_hints` | true | tell the agents where routes collide (see below) |
| `max_rounds`, `max_repairs` | 3, 1 | dialogue length; repair calls per agent turn and per replan |
| `llm_timeout_s`, `turn_timeout_s`, `cycle_timeout_s`, `verdict_timeout_s` | 60, 150, 300, 30 | wall-clock limits [s]; checked against each other at start-up |
| `num_ctx` | 8192 | Ollama context window (its own default is shorter than the prompts) |
| `log_file`, `run_id` | `llm_log.sqlite`, `dev` | where every LLM call and every planning cycle is recorded |
| `max_replan_attempts`, `replan_timeout_s` | 3, 60 | coordinator: replans after a REJECT (0 = none), limit per replan call [s]; code defaults, not in the file |

Launch arguments override the file: `world`, `robots`, `backend`, `model`, `run_id`, `log_file`, `episode_id`,
`fake_script`, `use_sim_time`, `params_file`.

**`conflict_hints` and experiments.** A `CONFLICT:` line is rule S-1 checked for the agents in advance,
so the agents make fewer unsafe plans and the gate catches less. Record the setting in every experiment;
set it to `false` to compare prompting alone with the gate. The routes are shown either way.

#### What is recorded

`llm_log.sqlite` holds every LLM request and reply (agent, transaction, attempt, round, latency, tokens,
error), the replanner's included (agent `replanner`), and one row per planning cycle (outcome, cause,
rounds, turns, skipped turns, plan versions, duration). Each `ProposedPlan` carries the summed tokens of
its attempt (`tokens_in`, `tokens_out`), read back from this log: the agents' turns for attempt 0, the
replanner's call for a replan.
After a batch of missions:

```bash
ros2 run mrs_llm_planner summary                       # every run in ./llm_log.sqlite
ros2 run mrs_llm_planner summary --run exp1_s01 --json
```

It prints, per run, the cycles approved and the fallback causes, time and turns per cycle, and LLM
calls, repairs, replans, failures and tokens: the numbers for comparing models.

Tests: `cd src/mrs_llm_planner && pytest -q` (155 tests, plus 1 that needs ROS; no LLM needed, they use
a scripted LLM and the real gate code). The replanner's own tests: `cd src/mrs_ethical_gate && pytest -q
test/test_llm_replanner.py test/test_ollama_client.py` (no Ollama needed). `test_nodes.py` runs the nodes and the gate node together and needs the built
and sourced workspace: under `colcon test` on the Macs it skips (Troubleshooting).

**Not done yet / known limits:**
- Replanning is a single central LLM call, not a new round of the agents' dialogue. Replanning through
  the dialogue (the implementation guide's and RoCo's design) is an open team decision; the current
  replanner could stay as a baseline condition.
- The replan prompt has the rejected plan, the goals and the constraints, but no map, routes or rules.
  It asks the model to keep every goal and to fix a passage conflict by making one robot wait. Small
  models may still move a target off its goal; the goal check then ends the cycle (`mission_mismatch`).
  Robot ids and targets are limited by the schema, so they cannot be misspelt.
- The replanner uses the agents' backend and model, except with `backend: fake`, where it calls Ollama.
- No replanning on blocked edges or failed tasks (needs Modules 3 and 6).
- Robot positions are the spawn positions until Module 3 publishes `/mrs/team_state`.
- `pause_world` needs a ros_gz bridge entry for the world's ControlWorld service.
- phi3.5 is small: its words often do not match its tasks, and it rarely coordinates without the
  conflict hints. Agreement rates are a property of the model; the process stays bounded either way.
- Anthropic does not enforce the reply schema here (prompt and checks only).

---

### 4.6 Module 7 — recording (`mrs_telemetry`)

Records each episode into one run folder, and checks the folder afterwards. First live recording on
Nov 26: a scripted episode (fake agents, real sim, gate and recorder) passed `check_run`; 35 s of sim time
made a 1.6 MB bag and an 8 MB Gazebo log.

```
results/<experiment>/<run_id>/
  run.json            what ran: git commit (and uncommitted files), host, world, robots, planner, recording settings
  bag/                MCAP bag: every canonical topic + /clock, /tf, /tf_static, /rosout, stamped in sim time
  gz_log/             Gazebo state log (state.tlog + meshes) for visual replay
  events.jsonl        one line per decision: mission, dialogue turns, plans, verdicts, task status, events
  llm_log.sqlite      the planner's LLM calls and planning cycles (§4.5)
  qos_overrides.yaml  how the recorder subscribed to latched topics
  ros_log/            every node's ROS log files (episode.launch.py sets ROS_LOG_DIR)
  sim/                robot SDFs and bridge.yaml from sim.launch.py
  check.json          check_run's report and the run's outcome (written by check_run)
```

`results/` is in `.gitignore`: run folders never go into Git.

#### Recording an episode

```bash
colcon build --packages-up-to mrs_telemetry     # also builds the sim, gate and planner
source install/setup.zsh

# everything in one launch: sim + world state + gate + planner + recorder; it sends the mission and stops
# once the robots get a plan (replans included), 600 s at most
ros2 launch mrs_telemetry episode.launch.py \
    mission:="robot_a: go to room_e. robot_b: go to room_w." duration:=600
ros2 launch mrs_telemetry episode.launch.py fake_script:=narrow_aisle mission:="robot_a: go to room_e. robot_b: go to room_w."   # no LLM
ros2 launch mrs_telemetry episode.launch.py experiment:=s1 run_id:=seed03    # results/s1/seed03/; send the mission yourself, Ctrl-C to stop
ros2 launch mrs_telemetry episode.launch.py start_source:=team_state margin:=3.0 mission:="..."   # the gate plans from Module 3's live positions

# afterwards
ros2 run mrs_telemetry check_run results/s1/seed03
ros2 bag info results/s1/seed03/bag
gz sim -s -r --playback results/s1/seed03/gz_log         # replay the Gazebo log: the server...
gz sim -g                                                # ...and, in a second terminal, the GUI (macOS needs both;
                                                         #    on Linux `gz sim -r --playback <dir>` alone works)
```

Without `mission:=`, send it from a second terminal with the `ros2 topic pub` line of §4.5, after
the robots have spawned.

**When it ends.** With `mission:=`, the episode ends by itself once the planning cycle is over: the
robots got a plan on `/mrs/validated_plan` (APPROVE, or FALLBACK when no plan was approved; a REJECT
that is replanned sends none, so replans are waited for), plus `end_grace_s` (5 s) for the last
messages. `end_on_plan:=false` keeps it running. `duration` is a hard limit counted from the launch,
Gazebo's start-up (about 20–25 s on a Mac) included; without a mission and without `duration`, the
episode runs until Ctrl-C. Once robots drive (Module 6), the end will have to wait for them.

**Always stop with Ctrl-C** (or `duration`). Every process gets SIGINT: the recorder closes the bag
and writes its `metadata.yaml`, Gazebo closes the state log, and the telemetry node writes a last
`telemetry_end` line. A recorder killed hard leaves a bag without `metadata.yaml`
(`check_run` says so); `ros2 bag reindex <run_dir>/bag` rebuilds it.

To record next to launches you start yourself, run only the recorder:
`ros2 launch mrs_telemetry record.launch.py run_dir:=results/dev/try1` (same `robots` as the sim).

| `episode.launch.py` argument | Default | Meaning |
|---|---|---|
| `scenario` | empty | a Workbook 2 scenario (`ros2 run mrs_sim list_scenarios`): sets `world`, `robots`, `mission`, `actors_file`, `world_state`, `start_source`, `margin` and `duration`; `start_source`, `margin` and `duration` given here win |
| `run_dir` | empty | the run folder; empty: `<results_root>/<experiment>/<run_id>` |
| `results_root`, `experiment`, `run_id` | `results`, `dev`, date-time + 4 random hex digits | where the run folder goes; parallel runs never share a default name |
| `world`, `robots` | `narrow_aisle`, `2` | passed to the sim, world state, gate and planner |
| `actors_file` | empty | actors that replace the world's (§4.2); the sim and the world state node both get it |
| `camera`, `gui` | `false`, `false` | robot cameras (simulated and recorded: large), Gazebo window |
| `record_gz_log` | `true` | the Gazebo state log |
| `scan` | `true` | record the LiDAR scans |
| `gate`, `planner` | `true`, `true` | start the gate, the planner |
| `executor` | `true` | start the executor (Module 6, no CBF yet): the robots drive the approved plan or go to their hold positions |
| `start_source`, `margin` | empty, empty | the gate's start positions (`spawns` or `team_state`, which needs `world_state`) and margin [s]; empty: `team_state` with `world_state`, else `gate.yaml`'s (`spawns`). Written to `run.json` when given |
| `backend`, `model`, `fake_script` | empty | planner settings; empty: `planner.yaml`'s (ollama, phi3.5) |
| `planner_params_file` | empty | the planner's parameter file instead of `mrs_llm_planner/config/planner.yaml` (e.g. `demo/planner_demo.yaml`) |
| `world_state` | `false` | also start Module 3 (`mrs_world_state`, same episode_id, same `actors_file`): the agents' prompts get each robot's live state; the gate then gets `start_source:=team_state` (unless given), and the mission waits for a TeamState with every robot. A scenario with `start_source: team_state` turns it on |
| `team_state_timeout_s` | `120` | with `world_state`: how long that wait may take [s, wall clock]; then the mission is not sent and the episode ends |
| `mission` | empty | mission to send (by `send_mission`, below); empty: send it yourself |
| `mission_timeout_s` | `90` | how long `send_mission` waits for its listeners and, with `world_state`, for a `/mrs/team_state` with every robot (so the first plan never reaches a gate that does not yet know where the robots are) |
| `end_on_plan`, `end_grace_s` | `true`, `5` | with a mission: end once the robots get a plan (with the executor: once they have carried it out), this many seconds later |
| `duration` | `0` | hard limit [s, wall clock, start-up included]; 0: none |

`record.launch.py` takes `run_dir`, `results_root`, `experiment`, `robots`, `camera`, `scan`,
`sim_time` (`false` when no Gazebo runs: with sim time, nothing reaches the bag before the first
`/clock`), `bag` and `events`.

#### What is recorded

- **The bag** records every topic in `mrs_common.names` for the fleet, plus `/clock`, `/tf`,
  `/tf_static` and `/rosout` (every node's log lines: the coordinator's `cycle_done` and `replan_*`,
  the gate's decisions), as MCAP (zstd). Topics are listed one by one, not matched by a pattern;
  rosbag2 adds a listed topic to the bag once a node publishes it, so the topics of modules that do
  not exist yet are absent, and `check_run` lists them. The latched topics (`/tf_static`,
  `/mrs/mission`, `/mrs/validated_plan`) are recorded transient-local, so the recorder gets them
  even if they were published before it subscribed.
- **events.jsonl** has one JSON line per message on a decision topic (`/mrs/mission`, `dialogue`,
  `proposed_plan`, `verdict`, `validated_plan`, `task_status`, `episode_event`, `safety_override`),
  and one per coordinator log line that is a decision no message carries: each replan step (`replan`,
  with `phase` start, success, failed or ignored, the attempt, latency and error) and `cycle_done`
  with the cycle's statistics. A replan that fails sends nothing to the gate; this is its record.
  Every line has `t` (sim time), `stamp`, `wall`, `type`, a one-line `summary` and the fields of
  that type: ids, round, speaker, text, plan summary, verdict, rule ids, constraint kinds, and so on.
  Safety overrides are written at most once per robot per second (the bag keeps all of them).
  ```
  {"t": 41.2, "type": "dialogue", "summary": "round 1: robot_b proposal: robot_a: a1 navigate room_e | robot_b: b1 navigate room_w (after a1)", ...}
  {"t": 63.9, "type": "verdict", "summary": "APPROVE", "verdict": "APPROVE", "rule_ids": [], ...}
  ```
  Load it with `pandas.read_json(path, lines=True)`.
- **run.json** is built up in sections, each written by whoever starts that part: `git` (commit,
  branch, dirty, changed files, from the folder you launched in), `recording`, `episode`, `sim`,
  `planner`. The experiment runner (Module 9) will add its own (scenario, seed, condition).
- **The planner's log** goes into the run folder (`log_file`, for the agents and the coordinator),
  with the run folder's name as `run_id`: `ros2 run mrs_llm_planner summary --log <run_dir>/llm_log.sqlite`.
- **One episode id** for the run: `episode.launch.py` passes `<experiment>_<run_id>` to the planner as
  `episode_id`, so every message, the events and the LLM log carry it, and `run.json` records it.
- **ROS log files** of every node go to `ros_log/` (`ROS_LOG_DIR`): the same lines as `/rosout`, also
  from before the recorder subscribed.

#### Checking a run: `check_run`

```
$ ros2 run mrs_telemetry check_run results/s1/seed03
run results/s1/seed03
  ok   run.json  s1/seed03, 3f2a9c1e04
  ok   bag       9518 messages on 32 topics, 61.5 s sim time, 4.21 MB
 warn  bag       empty, published by executor (Module 6): /mrs/task_status, /robot_a/cmd_vel_nominal, ...
 warn  bag       empty, published by world state (Module 3): /mrs/team_state, /robot_a/world_state, ...
  ok   events    12 lines: dialogue 6, mission 1, proposed_plan 1, validated_plan 1, verdict 1
  ok   outcome   approved; 1 plan to the gate (APPROVE), 0.21 s sim time
  ok   gz_log    state.tlog 0.85 MB
  ok   llm_log   6 LLM calls, 1 planning cycles
...
OK
```
(illustrative numbers)

It reads the bag's `metadata.yaml`, not the bag, so it needs no ROS (`python -m mrs_telemetry.check_run`
works too); `--json` prints the report for scripts. It saves the report, with the run's **outcome**, as
`<run_dir>/check.json` (`--no-write` to skip): approved or fallback and its cause (`rejected`,
`no_agreement`, `mission_mismatch`, ...), the plans sent to the gate and their verdicts, how many
replans started, failed, came too late or were repaired, their mean time, and the sim time from the mission to the
robots' plan (a replan whose plan the goal check refused counts as failed, "(1 by the goal check)"), e.g. `fallback: mission_mismatch; 2 plans to the gate (REJECT, REJECT), 2 replans, 1 failed,
10.0 s each, 23.0 s sim time`. It fails (exit code 1) when the bag did not close
cleanly, a required topic is empty (`/clock`, `/tf_static`, the mission, the dialogue, each robot's
`scan`, `odom` and `ground_truth`), `events.jsonl` has a broken line, or `record_gz_log` was on but
there is no `state.tlog`. It warns about topics of modules that do not exist yet, about a missing
`telemetry_end`, and when the number of a decision in `events.jsonl` differs from the bag's count on
that topic.

#### send_mission

`ros2 run mrs_telemetry send_mission --ros-args -p text:="..." -p wait_for:=3` publishes the mission
once, but only after `wait_for` subscribers have connected (in an episode: the coordinator, the
telemetry node and the recorder), and stays up 5 s for latecomers. With `-p wait_for_plan:=true` it
then waits for the robots' plan (plus `grace_s`) and exits, which is how `episode.launch.py` ends. `ros2 topic pub --once` can send
before they are connected, and the mission is then lost for them. With `-p team_state_robots:=N` it also
waits, before sending, for a `/mrs/team_state` with N robots (`episode.launch.py world_state:=true` sets
it): a gate with `start_source: team_state` rejects every plan as `unknown_robot` until it has one, and
Module 3 leaves out robots it has no pose for yet. None within `team_state_timeout_s` (60 s): it does
not send and exits with code 2.

With `world_state:=true`, gate settings other than `start_source` come from top-level arguments that
`gate.launch.py` declares, e.g. `margin:=3.0` (the team_state error budget, `config/gate.yaml`) or
`rules_file:=$(ros2 pkg prefix mrs_ethical_gate)/share/mrs_ethical_gate/config/rules_all.yaml`.

#### Full-chain demo: `demo/run_demo.sh`

One command for the whole chain: sim + world state (Module 3) + LLM planner (phi3.5 on Ollama) +
gate + recorder, on `narrow_aisle` with two robots that swap rooms through the one-lane aisle.

```bash
conda activate mrs-ethics && cd code/mrs-ethics && source install/setup.zsh
ollama serve &               # if the Ollama app is not running; once: ollama pull phi3.5

demo/run_demo.sh             # scripted dialogue (both robots enter the aisle at once) + real phi3.5 replans
demo/run_demo.sh live        # real phi3.5 dialogue + real replans (slower, less predictable)
demo/run_demo.sh scripted ~/mrs-demo-runs/try1    # choose the run folder
```

It runs `episode.launch.py world_state:=true margin:=3.0` with the gate's `config/rules_all.yaml` and
the planner parameters `demo/planner_demo.yaml` (a copy of `planner.yaml` with all six rules and longer
LLM time limits; `planner.yaml` itself is unchanged). The episode ends once the robots get a plan
(APPROVE, or FALLBACK after 3 failed replans). Then it runs `check_run`, prints every attempt (plan, LLM
calls, verdict, constraints; `demo/summarize.py <run folder>` does this for any run) and the run folder.

Run folders go to `~/mrs-demo-runs/<mode>_<date-time>` by default, outside the repository: the
repository is on the Desktop, which iCloud syncs on some Macs, and syncing a run's bag while phi3.5 runs
slowed the LLM calls down.

First run that went through (Dec 2, `scripted`, Mac with M2 and 8 GB, on AC power but with the battery
at 8–12 %, `kernel_task` at about 75 % CPU and a load average around 20, Chrome and VS Code open):

| Attempt | Plan to the gate | Verdict | Constraint |
|---|---|---|---|
| 0 (scripted) | robot_a → room_e, robot_b → room_w, no order | REJECT `capacity_exceeded` (S-1) | order_before: robot_a waits for b1 |
| 1 (phi3.5, 252 s) | b1 after a1 (the opposite order: also resolves S-1) | REJECT `node_occupied` (S-4): robot_b drives through room_e where robot_a stops | forbid_node: robot_a must not end at room_e |
| 2 (phi3.5, 253 s) | robot_a → room_e_s; b1 after a1, then b2 wait at room_w_n | APPROVE | |

Mission to APPROVE: 510 s wall clock; the whole launch, Gazebo start-up included: 561 s. Each replan was
one phi3.5 call of 259–283 output tokens. On a quiet machine the calls should be shorter (agent calls took
12–42 s earlier that day), but that has not been measured for the demo yet.

`live` has not gone through yet: two runs the same evening ended without agreement after 3 dialogue rounds
(705 s and 897 s, then FALLBACK; no plan reached the gate). Every reply parsed as JSON, but the plans were
unusable: a last task that does not end at the robot's goal, circular `depends_on`, or a `depends_on` on a
task that does not exist; the repairs did not fix them, so the agents skipped their turns. Calls took
27–289 s each. Use `scripted` for a live demo.

Known issues:
- `planner.yaml` tells the agents S-1, P-1, P-2 (the gate's defaults). With `rules_file:=rules_all.yaml`
  the gate checks more than the agents were told, unless `planner_params_file` says otherwise (the demo's does).
- A robot on an edge that Module 3 marked blocked (its LiDAR saw the way blocked for 3 s) makes the gate
  reject every plan as `unknown_robot` (fail closed; what to do there waits for Module 6).
- No executor yet (Module 6): after APPROVE the robots do not move.

Tests: `cd src/mrs_telemetry && pytest -q` (24 run without ROS; the telemetry-node and launch tests
need the built and sourced workspace).

**Not done yet:**
- The guide's size check (5 minutes, 3 robots) has not been run; the first run suggests about 15 MB of
  bag and 70 MB of Gazebo log per 5 minutes with 2 robots, so no scan throttle is planned.
- Foxglove cannot show the robots yet: nothing publishes robot models or `/mrs/markers` (Module 8).
- `/clock` is recorded at Gazebo's full rate (1000 messages per sim second): most messages, little size.
- On Linux, Docker and HPC the Gazebo server will need `--headless-rendering` (Module 2, not added yet).
- `results.json` (metrics) is Module 11.

---

## 5. Adding your own package (Modules 2–8)

1. Create it in `src/` as **ament_python** (only message packages are CMake):

   ```bash
   cd src && ros2 pkg create <name> --build-type ament_python --dependencies rclpy mrs_msgs mrs_common
   ```

2. In its `setup.py`, declare pytest the modern way (otherwise `colcon test` runs 0 tests):

   ```python
   extras_require={"test": ["pytest"]},     # not tests_require
   ```

3. Copy `src/mrs_common/pytest.ini` into the new package (lets `pytest` find the package before building).
4. One node per file; dev-only nodes go in a `dev_nodes/` folder.
5. Never block a ROS callback with an LLM call; run it in a worker thread (Module 4).
6. Tests that need ROS must **not** skip at module level (`pytest.skip(...)` / `importorskip` at the
   top of a file): ROS's `launch_testing` pytest plugin turns that into "skip the whole folder".
   Use this pattern instead (see `test_roundtrip.py`):

   ```python
   try:
       from mrs_msgs.msg import ProposedPlan
       ROS_ERROR = None
   except ImportError as e:
       ROS_ERROR = str(e)

   pytestmark = pytest.mark.skipif(ROS_ERROR is not None, reason=f"needs the built workspace: {ROS_ERROR}")
   ```

7. Add a row to the status table at the top of this guide and a section under "Using the modules".

---

## 6. Changing the interfaces

Interfaces are agreed in week 1 and frozen in week 3 (tag `interfaces-v1`).

- Before the freeze: open a PR; the owner of each affected message reviews it.
- After the freeze: a change to `src/mrs_msgs` needs all four members to approve.
- A change in meaning of a `TeamPlan` field bumps `SCHEMA_VERSION` in `plan_schema.py`.
- After editing a `.msg` file: add it to `CMakeLists.txt` if new, run `pytest test/test_msg_files.py`
  (catches the usual mistakes before a long build), then `colcon build`.
- In `.msg` files, never put a comment after a string constant and never use `=` in a comment:
  both are read as part of a constant.

Change log:

- **Nov 4 — `DialogueTurn`** (PR #14). `agree` is replaced by `kind` (`prompt` / `proposal` / `agreement` /
  `discussion`) and `next_speaker` is added, so an agent can propose without agreeing and the coordinator
  can name the next speaker (Module 4 agreement protocol). `make_dialogue_turn` changed accordingly and
  gained the helpers `make_turn_prompt`, `make_proposal`, `make_agreement`, `make_discussion`;
  `R.NO_AGREEMENT` was added. No node used the message yet. After pulling: `colcon build`, then `pytest`.

---

## 7. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `ros2: command not found` | conda env not active | `conda activate mrs-ethics` |
| `Package 'mrs_common' not found` | terminal not sourced | `source install/setup.zsh` |
| `ModuleNotFoundError: No module named 'mrs_common'` in pytest | old copy without `pytest.ini` | add `pytest.ini` to the package |
| pytest: `collected 0 items / 1 skipped` | a test file skips at module level | use the `skipif` pattern (§5) |
| Tests skipped: "needs the built and sourced workspace" | not built or not sourced | `colcon build`, `source install/setup.zsh` |
| `error: option --editable not recognized` | `--symlink-install` with setuptools 80 or newer | use plain `colcon build`; then `rm -rf build/<pkg> install/<pkg>` |
| `colcon test`: `Ran 0 tests`, exit code 5 | `setup.py` uses `tests_require` | use `extras_require={"test": ["pytest"]}`, rebuild |
| `Could not load library libmrs_msgs__rosidl_typesupport_...dylib` / `type support not from this implementation` | macOS strips `DYLD_LIBRARY_PATH` under `colcon test` | run `pytest` from a sourced terminal instead |
| Subscriber never receives anything | QoS mismatch or wrong topic string | both sides use `qos_for(topic)` and names from `mrs_common.names`; check `ros2 topic info -v <topic>` |
| pydantic errors on import | pydantic 1.x installed | `conda env update -f environment.yml --prune`; if it stays 1.x, change `pydantic` to `"pydantic>=2"` in `environment.yml` (PR) |
| `PackagesNotFoundError` on `conda env create` | a package in the file has no RoboStack build for macOS arm64 | remove it from `environment.yml` (see the implementation guide, Module 0 step 2) |
| Warnings about `install_name_tool` / code signature during build | normal on Apple Silicon conda | ignore |
| `malformed launch argument` | launch arguments need `:=` | `world:=narrow_aisle`, not `world=narrow_aisle` |
| `sim_check` fails right after launch | robots still spawning (takes about 10 s) | wait for both `Entity creation successful` lines, run it again |
| Gazebo or bridge processes left over after Ctrl-C | a launch was killed hard | `pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f static_transform_publisher` |
| `gz sdf -k` warns `gz_frame_id ... not defined in SDF` | Gazebo-specific tag, read by the sensors | ignore |
| A new world fails `test_nodes_and_edges_clear_of_walls` | a node or edge is too close to a wall | move the node, or widen the gap in the `.sdf` |
| `AttributeError: ... DialogueTurn ... 'kind'` or `unexpected keyword 'agree'` | built against the old `DialogueTurn` | `colcon build --packages-up-to mrs_common`, then `source install/setup.zsh` |
| `colcon build --packages-select mrs_llm_planner`: `Failed to find ... package.sh` | its dependencies are not built yet | `colcon build --packages-up-to mrs_llm_planner` once |
| Planner: nothing happens after `ros2 topic pub /mrs/mission` | the same mission text as before (ignored), or the mission was refused | change the text; look for `mission refused` in the planner log (robot or node name wrong) |
| Planner: every turn `I skip this turn: my language model did not answer in time` / `failed` | Ollama not running, model not pulled, or too slow | `ollama serve` / the Ollama app, `ollama pull phi3.5`; raise `llm_timeout_s` (and `turn_timeout_s` above (1 + `max_repairs`) x it) |
| Planner log: `the LLM backend refused the reply schema` | an older Ollama without structured outputs | update Ollama; meanwhile it runs in plain JSON mode |
| Planner: `HTTP 500 ... token repeat limit reached` | the model looped and Ollama stopped it | the turn is skipped and the dialogue goes on; frequent: try another model |
| Planner or gate never time out without Gazebo | `use_sim_time` is true but nothing publishes `/clock` | add `use_sim_time:=false` |
| `ros2 topic echo /mrs/verdict --once` waits forever | the verdict came before echo started (not latched) | start the echo before sending the mission |
| `topic ... does not appear to be published yet` | the CLI cannot see the publisher or its type | give the type and skip the cached graph: `ros2 topic echo <topic> <type> --no-daemon`; same `ROS_DOMAIN_ID` in every terminal |
| `ros2 topic echo /mrs/dialogue` shows cut-off text | echo truncates strings to 128 characters | add `--full-length` (and `--field text` for the words only) |
| `conda env update` crashes: `cannot import name 'ArgsKwargs' from 'pydantic_core'` | `PYTHONPATH` from a sourced ROS workspace points conda (base Python) at the project env's packages | run it in a fresh terminal, or `env -u PYTHONPATH conda env update -f environment.yml --prune` |
| Planner: `replan_failed` with `model '...' not found (status code: 404)` | the model is not pulled in Ollama, or a typo in `model` | `ollama pull <model>`; the replanner uses the planner's `model` setting |
| Planner: `fallback ... mission_mismatch "replanned plan: ..."` | the replanner's plan dropped a robot or moved its goal | expected with small models; see §4.5 known limits |
| `ros2 bag record`: `Invalid choice 'mcap'` / storage plugin not found | `rosbag2_storage_mcap` missing from the env | `conda env update -f environment.yml --prune` (it is listed there) |
| `check_run`: `no metadata.yaml` | the recorder was killed, not stopped with Ctrl-C | `ros2 bag reindex <run_dir>/bag`; next time stop with Ctrl-C or `duration:=` |
| Recording: the bag is empty or starts late | sim time: nothing is written before Gazebo's first `/clock` | start Gazebo (or use `record.launch.py sim_time:=false` without it) |
| `episode.launch.py`: `<run_dir>/bag already exists` | the run folder was used before | give a new `run_id` (or leave it empty for the date-time) |
| `check_run`: `/mrs/mission: no messages` | no mission was sent, or it was sent before the recorder started | use `mission:=` on `episode.launch.py`, or send it after the recorder is up |
| `check_run`: `llm_log: N LLM calls, 0 planning cycles` | run before Nov 26: the coordinator wrote its cycle row to `./llm_log.sqlite` | fixed in `planner.launch.py` (`log_file` reaches the coordinator too); rerun |

Still stuck: run `ros2 run mrs_common check_interfaces` and `pytest -q -rs`, and paste both outputs.
