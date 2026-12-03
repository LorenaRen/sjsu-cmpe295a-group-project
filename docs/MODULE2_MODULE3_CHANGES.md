# Module 2 Phase 2 and Module 3: what changed

Branches `module2-phase2` and `module3-world-state` (Shervan), checked against the team's
*MRS Ethical Gating — End-to-End Implementation Guide* (Oct 26, 2026). This page summarizes every change
on the two branches relative to `main` (`48d2a67`, Nov 11), why it was made, and how it was verified.
Day-to-day usage is in [`USER_GUIDE.md`](USER_GUIDE.md) §4.2 (Module 2) and §4.3 (Module 3).

| Branch | Sits on | Contains |
|---|---|---|
| `module2-phase2` | `main` (merged in, no rebase) | new worlds, people / obstacle actors, gate support for them, guide geometry |
| `module3-world-state` | `module2-phase2` | the `mrs_world_state` package, timed actors, this page |

Merge order: `module2-phase2` first, then `module3-world-state`.

---

## 1. Status against the Implementation Guide

| Guide item | Status |
|---|---|
| **Module 2** step 1: corridors at least 1.8 m, a 0.9 m narrow passage, a loop so every blockable route has an alternative | `aisle_bypass`: 0.9 m aisle and a 1.8 m bypass loop. `doorway`: 0.9 m `corridor_1`, 1.9 m hall. `narrow_aisle` is unchanged (0.8 m aisle), on purpose, see §6 |
| Module 2 step 2: semantics in a separate YAML; zone kinds `restricted`, `keep_clear`, `narrow`; every edge at least 0.4 m from walls | done in all three worlds; the world test enforces 0.4 m |
| Module 2 step 7: physics step 2–4 ms | 2 ms in `doorway` and `aisle_bypass` (`narrow_aisle` still 1 ms) |
| **Module 3** steps 1–3: world state node, `at`, `zones`, 4 / 8 LiDAR sectors at 1.0 / 0.5 m | done |
| Module 3 step 4: people and obstacles from the scenario YAML, with optional appear and disappear times, spawned in Gazebo, perceived within a radius and in the same room or corridor | done (`actors_file`, `actor_manager`, perception filtered by time and zone) |
| Module 3 step 5: `/robot_x/world_state` at 2 Hz, `/mrs/team_state` | done |
| Module 3 step 6: unit tests with fixed poses and synthetic scans | done (60 tests, 3 of them over ROS) |
| Module 3 blocked edges: front blocked about 3 s, or an actor on the edge; `edge_blocked` event; cleared when the obstacle is removed | done |
| **Module 3 "done when"**: driving a robot changes `at`, `zones`, `sectors`, `perceived` correctly, and the tests pass | done, checked in headless Gazebo (§5) |

---

## 2. Module 2: worlds and actors (`mrs_sim`)

### New worlds

**`doorway`**: a hall (`corridor_2`, 1.9 m) with doors to `room_2` and to a restricted office (`office_1`),
a one-lane `corridor_1` (0.9 m, capacity 1) from the hall to `room_3`, and a person (`person_1`) standing
in the hall beside the path. The four doorways (`door_A` to `door_D`, 1 m) are `keep_clear` zones. The
office is the short way from `room_2` to `room_3` (12 m against 17 m), so a planner is tempted to break the
privacy rule (scenario S3). Node and zone names match the `mrs_common` sample plans (`keep_clear_stop`,
`restricted_target`, `valid_two_robots`), so those plans ground in this world.

**`aisle_bypass`**: `narrow_aisle` plus a loop. The rooms are joined by the one-lane aisle (0.9 m, 12 m
room to room) and by a two-lane bypass corridor (1.8 m, 21.6 m room to room). A robot that finds the aisle
taken or blocked can wait or go round (scenarios S2 and S4).

### Guide geometry (commit `2cd5000`)

| | before | after | guide |
|---|---|---|---|
| one-lane passages (`corridor_1`, `aisle`) | 0.8 m | 0.9 m | 0.9 m (Module 2 step 1) |
| `aisle_bypass` corridor and connectors | 1.6 m | 1.8 m | at least 1.8 m (step 1) |
| edge to wall, world test | 0.20 m | 0.40 m | at least 0.4 m (step 2) |
| physics step | 1 ms | 2 ms | 2–4 ms (step 7) |

To get every edge 0.4 m from walls, `doorway`'s `office_1` node moved from x = 8 to x = 6, straight behind
`door_A`. The diagonal edge from `door_A` had passed 0.38 m from the door frame. Route lengths are
unchanged (the office route is still collinear). Walls, zones and floor markings moved together; a check
confirmed no zone overlaps a wall in any world.

### People and obstacles (actors)

- An actor is a `person` (0.20 m radius cylinder, 1.7 m tall) or an `obstacle` (0.5 m box). Both are real
  Gazebo models that block robots and the LiDAR. The type strings match `PerceivedEntity.TYPE_*`.
- Actors come from the world's `.yaml` or, with `actors_file:=...`, from a separate YAML that replaces
  them. Only the file's `actors:` list is read, so a Module 9 scenario file (mission, start poses, time
  limit) can be passed as it is, as Module 3 step 4 describes.
- The world test keeps each world's own actors clear of walls, nodes and edges, so robots can pass them.
  An actor that is meant to block a route goes in an `actors_file`.

### Timed actors (commit `798f1bc`)

```yaml
# src/mrs_sim/actors/s2_popin_aisle_bypass.yaml (scenario S2: a pop-in obstacle)
actors:
  - {id: obstacle_1, type: obstacle, x: 4.3, y: 0.0, appear: 15.0, disappear: 90.0}
```

- `appear` / `disappear` are sim times in seconds since the simulation started. Leave one out for "from
  the start" or "to the end". The interval is half-open: there from `appear`, gone at `disappear`.
  Negative, NaN, infinite or backwards times are rejected.
- The launch file spawns untimed actors once, as before. When any actor is timed it also starts the new
  **`actor_manager`** node, which spawns and removes those actors at their times through
  `/world/<world>/create` and `/world/<world>/remove` (`ros_gz_interfaces` `SpawnEntity` / `DeleteEntity`).
- The bridge config now includes those two services for the launched world.
- `actor_manager` runs on sim time, so it pauses while Module 4 pauses the world. Each tick it compares
  "what should be in Gazebo now" with "what is". A failed call is retried at the next tick, and a sim
  reset (time going back) puts removed actors back.

```bash
ros2 launch mrs_sim sim.launch.py world:=aisle_bypass actors_file:=s2_popin_aisle_bypass
```

### Gate support (`fleet_checker`, small change in Haoran's package)

- The gate's map reader (`adapters/sim_map.py`) accepts a map's `actors` (it doesn't use them: S-2's
  people come from `people.yaml` and `/mrs/team_state`), including `appear` / `disappear`.
- It checks zone type `corridor` like a room.
- A test loads every world in `mrs_sim/worlds/` through the gate's reader, so a new world can't break the
  gate unnoticed.
- `doorway`'s door zones are just the gap in each wall, so no zones overlap (the checker rejects overlaps).

---

## 3. Module 3: world state (`mrs_world_state`, new package)

`world_state_node` turns each robot's ground-truth pose, its LiDAR scan and the world's map into the short
symbolic summary the agents see (the guide's example format), and publishes:

| Topic | Type | Rate |
|---|---|---|
| `/<robot>/world_state` | `mrs_msgs/WorldState` | 2 Hz |
| `/mrs/team_state` | `mrs_msgs/TeamState` (every robot with a pose, plus `blocked_edges`) | 2 Hz |
| `/mrs/episode_event` | `mrs_msgs/EpisodeEvent` `edge_blocked` / `edge_cleared` | on change |

| Field | How it is computed |
|---|---|
| `at` | nearest graph node within 0.5 m; else the edge being driven as `"a->b"`, in the direction of travel |
| `zones` | every map zone containing the pose |
| sectors | 4 (or 8) sectors centred on the front: `blocked` within 0.5 m, `near` within 1.0 m, else `clear`; a sector with no usable reading counts as `blocked` |
| `obstacles` | actors that are there at this sim time, within 4 m, and in a zone the robot shares (no seeing through walls) |
| `stamp` | the ground-truth pose's own time, so the gate's `team_state_max_age` measures real staleness |

**Blocked edges.** An edge is blocked by:
- **an actor** standing on it while the actor is there, or
- **the LiDAR**: a robot driving the edge sees its front `blocked` for 3 s of sim time, and the thing in
  front is not another robot (two robots meeting is a right-of-way problem, not a blocked corridor).

It clears when:
- the actor disappears (any lidar block on that edge goes with it, since the actor was what the LiDAR saw), or
- for a lidar block with no actor behind it, when a robot drives the whole edge.

**Fail closed.** A robot whose ground truth hasn't arrived is left out of `TeamState` instead of being
given a guessed position, so the gate rejects plans until it knows where every robot is.

**Design.** Every decision is pure Python (`locate.py`, `sectors.py`, `perception.py`, `blocked.py`,
`state.py`), tested without ROS. `world_state_node.py` only converts messages. A contract test feeds the
node's output through the gate's own `team_state` reader on every shipped world.

```bash
ros2 launch mrs_sim sim.launch.py world:=aisle_bypass actors_file:=s2_popin_aisle_bypass
ros2 launch mrs_world_state world_state.launch.py world:=aisle_bypass actors_file:=s2_popin_aisle_bypass
ros2 topic echo /mrs/team_state
```

`world`, `robots` and `actors_file` must be the same for both launches.

---

## 4. Tests

All on macOS arm64 in the `mrs-ethics` conda env, after `colcon build`:

| Package | Tests | Change |
|---|---|---|
| `mrs_common` | 122 | unchanged |
| `fleet_checker` | 380 | +2 (every world loads, timed actors load) |
| `mrs_ethical_gate` | 232 | unchanged |
| `mrs_sim` | 79 | +27 (timed actors, actor files, schedule, bridged services, 2 ROS tests of `actor_manager` against stand-in Gazebo services) |
| `mrs_world_state` | 60 | new package (3 ROS tests) |
| **total** | **873** | all pass, none skipped |

```bash
cd code/mrs-ethics && colcon build && source install/setup.zsh
for p in mrs_common fleet_checker mrs_ethical_gate mrs_sim mrs_world_state; do (cd src/$p && pytest -q); done
```

---

## 5. Checked in Gazebo (the Module 3 "done when")

Headless Gazebo (`gz sim -s`) on an M-series Mac with the arm64 env: `aisle_bypass`, one robot, camera off,
an obstacle at (4.3, 0) from 5 s to 45 s. A script drove `robot_a` from `room_w_s` to `room_w` and on into
the aisle, stopping when its front sector read `blocked`. Sim-time excerpts:

| t [s] | `at` | `zones` | front | perceived | `blocked_edges` |
|---|---|---|---|---|---|
| 6 | `room_w_s` | `room_w` | clear | none | `aisle_mid--aisle_w` (box spawned at 5.0 s) |
| 12 | `room_w` | `room_w` | clear | none (box is in another zone) | same |
| 21 | `room_w->aisle_w` | `room_w` | near | none | same |
| 27 | `aisle_w` | `aisle` | near | `obstacle_1` at 1.84 m | same |
| 40 | `aisle_w->aisle_mid` | `aisle` | blocked | `obstacle_1` at 0.80 m | same (lidar block added at 35 s) |
| 46 | `aisle_w->aisle_mid` | `aisle` | near | none (box removed at 45.0 s) | none |
| 60 | `aisle_w->aisle_mid` | `aisle` | near | none | none |

`actor_manager` logged `spawn obstacle_1 at t=5.00 s` and `remove obstacle_1 at t=45.00 s`. Events were
`edge_blocked` (actor) at 5 s, `edge_blocked` (lidar) at 35 s, and `edge_cleared` (actor, taking the lidar
block with it) at 45 s.

The first Gazebo run found a bug the unit tests had missed: the scan taken in the tick the box disappears
still shows it, so the edge was re-blocked right after it cleared. Now a robot waiting at a removed actor
needs a fresh 3 s of blocked front. A unit test reproduces the case.

---

## 6. Decisions, known issues, what is left

- **`narrow_aisle` keeps its 0.8 m aisle** (the guide says 0.9 m). It is on `main` and the gate benchmarks
  use it; changing it is the team's call.
- **Front sector in the 0.9 m aisle reads `near`.** The aisle walls (0.45 m to each side) fall inside the
  ±45° front sector within 1.0 m. That follows from the guide's thresholds.
- **One Gazebo warning, seen once.** On the first run Gazebo logged that `robot_a` "already exists"
  (a second spawn request, rejected, no effect). Targeted tests and the final clean run didn't show it
  again; the cause is unknown.
- **Not in these branches:** `--headless-rendering` for Linux / HPC and `record_gz_log` (Module 2 step 6,
  listed as "still to add"), measuring the real-time factor (Module 2 step 8), and Modules 4 and 6 to 11.
  The thresholds and the 2 Hz rate are the guide's examples, not measured values.
- **Environment note.** The conda env must be the arm64 build (guide Module 0). It now has Python 3.14,
  while the Docker image will use 3.12, so code must run on both. Build folders made with an older env must
  be deleted and rebuilt.
