"""One recorded episode: simulation, gate, planner and recorder, all writing to one run folder (Module 7).

  ros2 launch mrs_telemetry episode.launch.py                                  # run until Ctrl-C; send the mission yourself
  ros2 launch mrs_telemetry episode.launch.py \
      mission:="robot_a: go to room_e. robot_b: go to room_w." duration:=600  # scripted: ends when the robots
                                                                               # get a plan; 600 s at most
  ros2 launch mrs_telemetry episode.launch.py fake_script:=narrow_aisle mission:="..."   # no LLM
  ros2 launch mrs_telemetry episode.launch.py experiment:=s1 run_id:=seed03 gui:=true
  ros2 launch mrs_telemetry episode.launch.py world_state:=true margin:=3.0 mission:="..."  # live positions
  ros2 launch mrs_telemetry episode.launch.py scenario:=narrow_swap            # a Workbook 2 scenario
                                                                               # (ros2 run mrs_sim list_scenarios)

world_state:=true also starts Module 3 (mrs_world_state) and gives the gate start_source team_state: it
checks plans from where /mrs/team_state says the robots are, not from the spawn points. The mission is
then sent only once a TeamState with every robot has come (team_state_timeout_s; if none comes, the
episode ends without a mission). The gate's other settings come from top-level arguments its launch file
declares, e.g. margin:=3.0 (the team_state error budget: mrs_ethical_gate config/gate.yaml) or
rules_file:=<gate config/rules_all.yaml>. planner_params_file:= replaces config/planner.yaml.
start_source:= sets the gate's start source explicitly (team_state needs world_state:=true).

scenario:=<name> (mrs_sim/scenarios) sets world, robots, mission, the actors, world_state, start_source,
margin and duration from the scenario file; start_source, margin and duration given here win.

The executor (Module 6, no CBF yet) runs by default (executor:=false leaves it out): the robots drive the
approved plan. With a mission and end_on_plan, the episode then ends once every robot has carried out its
plan (APPROVE) or reached its hold position (FALLBACK), plus end_grace_s.

The run folder (run_dir, or <results_root>/<experiment>/<run_id or date-time>) gets:
  bag/ (MCAP), gz_log/ (Gazebo state log), events.jsonl, llm_log.sqlite, run.json, ros_log/ (every node's
  log files), sim/ (generated files); check_run adds check.json.
With a mission, the episode ends by itself once the planning cycle is over: the robots got a plan
(APPROVE, or FALLBACK when none was approved; replans in between are waited for), plus end_grace_s.
end_on_plan:=false keeps it running. duration is a hard limit from the launch on, Gazebo's start-up
included. Stop with Ctrl-C (or let these end it): every process gets SIGINT, so the bag and the Gazebo
log are closed properly. Then: ros2 run mrs_telemetry check_run <run_dir>.

Module 9 (the experiment runner) will start this per scenario and seed; until then it is the way
to record a run by hand.
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mrs_telemetry import run_folder as RF
from mrs_telemetry.launch_helpers import TRUE, recording_actions, resolve_run_dir
from mrs_telemetry.episode_end import NO_TEAM_STATE

ARGS = {
    "scenario": ("", "a scenario (mrs_sim/scenarios name or path): sets world, robots, mission, actors_file, "
                     "world_state, start_source, margin and duration; start_source, margin and duration given here win"),
    "run_dir": ("", "the run folder; empty: <results_root>/<experiment>/<run_id>"),
    "results_root": ("results", "where run folders go"),
    "experiment": ("dev", "experiment name (a folder under results_root)"),
    "run_id": ("", "run name; empty: the date and time"),
    "world": ("narrow_aisle", "mrs_sim world"),
    "robots": ("2", "fleet size"),
    "camera": ("false", "robot cameras (simulated and recorded)"),
    "gui": ("false", "open the Gazebo GUI"),
    "record_gz_log": ("true", "write the Gazebo state log"),
    "scan": ("true", "record the LiDAR scans"),
    "actors_file": ("", "actors that replace the world's (mrs_sim/actors/ name or path); the sim and the world "
                        "state node both get it"),
    "gate": ("true", "start the gate (Module 5)"),
    "planner": ("true", "start the planner (Module 4)"),
    "executor": ("true", "start the executor (Module 6): the robots drive the approved plan"),
    "planner_params_file": ("", "the planner's parameters; empty: mrs_llm_planner config/planner.yaml"),
    "world_state": ("false", "start the world state (Module 3); the gate then uses start_source team_state"),
    "start_source": ("", "where the gate's plans start: spawns or team_state; empty: team_state with world_state, "
                         "else gate.yaml's (spawns)"),
    "margin": ("", "the gate's margin [s]; empty: gate.yaml's"),
    "team_state_timeout_s": ("120", "with world_state: how long to wait for a TeamState with every robot "
                                    "before sending the mission (wall clock; then the episode ends unsent)"),
    "backend": ("", "planner LLM backend; empty: planner.yaml's (ollama)"),
    "model": ("", "planner model; empty: planner.yaml's (phi3.5)"),
    "fake_script": ("", "planner backend fake with a scripted dialogue, e.g. narrow_aisle"),
    "mission": ("", "mission text to send; empty: send it yourself (ros2 topic pub ...)"),
    "mission_timeout_s": ("90", "how long send_mission waits for the planner and recorders to subscribe"),
    "end_on_plan": ("true", "with a mission: end the episode once the robots get a plan (APPROVE or FALLBACK) "
                            "and, with the executor, have carried it out"),
    "end_grace_s": ("5", "seconds to keep recording after that"),
    "duration": ("0", "hard limit: stop after this many seconds (wall clock, Gazebo's start-up included); 0: none"),
}


def _config(package: str, name: str) -> str:
    return os.path.join(get_package_share_directory(package), "config", name)


def _include(package: str, launch_file: str, args: dict) -> IncludeLaunchDescription:
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments={k: str(v) for k, v in args.items()}.items())


def _resolve(context) -> tuple[dict, dict]:
    """Every launch argument's value, with a scenario's filled in; and the scenario's run.json section."""
    v = {name: LaunchConfiguration(name).perform(context) for name in ARGS}
    if not v["scenario"]:
        return v, {}
    from mrs_sim.scenario import load_scenario

    sc, path = load_scenario(v["scenario"])
    v.update(world=sc.world, robots=str(sc.robots), mission=sc.mission)
    if sc.has_actors:
        v["actors_file"] = str(path)          # the scenario file is an actors file (its `actors:` list)
    if not v["start_source"]:
        v["start_source"] = sc.start_source
    if v["start_source"] == "team_state":
        v["world_state"] = "true"
    if not v["margin"] and sc.margin is not None:
        v["margin"] = str(sc.margin)
    if float(v["duration"]) <= 0:
        v["duration"] = str(sc.wall_limit_s)
    return v, {"id": sc.id, "file": str(path), "title": sc.title, "time_limit_s": sc.time_limit_s,
               "expected": sc.expected.model_dump()}


def _setup(context):
    values, scenario = _resolve(context)
    get = values.__getitem__
    yes = lambda name: get(name).lower() in TRUE  # noqa: E731
    if get("run_dir"):
        run_dir = resolve_run_dir(get)
    else:
        run_dir = RF.run_dir_for(get("results_root"), get("experiment"), get("run_id")).expanduser().resolve()
    robots, world = int(get("robots")), get("world")
    planner, gate, events = yes("planner"), yes("gate"), True
    world_state = yes("world_state")
    executor = yes("executor")
    start_source = get("start_source") or ("team_state" if world_state else "")
    if gate and start_source == "team_state" and not world_state:
        raise RuntimeError("start_source:=team_state needs the world state: add world_state:=true")
    planner_params = get("planner_params_file") or _config("mrs_llm_planner", "planner.yaml")

    # one id for the run folder, every message (episode_id) and the LLM log; RF.safe_name keeps it a plain token
    episode_id = RF.safe_name(f"{run_dir.parent.name}_{run_dir.name}")
    # every node started below writes its ROS log files into the run folder (they hold the same lines as /rosout,
    # also from before the recorder subscribed)
    actions = [SetEnvironmentVariable("ROS_LOG_DIR", str(run_dir / RF.ROS_LOG))]
    actions += recording_actions(run_dir, robots=robots, camera=yes("camera"), scan=yes("scan"), sim_time=True,
                                 bag=True, events=events)
    RF.update_run_json(run_dir, "episode", {
        "episode_id": episode_id, "world": world, "robots": robots, "mission": get("mission"),
        "duration_s": float(get("duration")), "end_on_plan": bool(get("mission")) and yes("end_on_plan"),
        "gate": gate, "planner": planner, "world_state": world_state, "executor": executor})
    if scenario:
        RF.update_run_json(run_dir, "scenario", scenario)
    RF.update_run_json(run_dir, "sim", {"world": world, "robots": robots, "camera": yes("camera"),
                                        "gui": yes("gui"), "record_gz_log": yes("record_gz_log"),
                                        "actors_file": get("actors_file")})

    actions.append(_include("mrs_sim", "sim.launch.py", {
        "world": world, "robots": robots, "camera": get("camera"), "gui": get("gui"),
        "run_dir": run_dir / RF.SIM, "record_gz_log": get("record_gz_log"), "gz_log_dir": run_dir / RF.GZ_LOG,
        "actors_file": get("actors_file")}))
    if world_state:
        # the same episode_id as the planner's, so the gate can check that a snapshot belongs to this episode
        actions.append(_include("mrs_world_state", "world_state.launch.py",
                                {"world": world, "robots": robots, "use_sim_time": "true", "episode_id": episode_id,
                                 "actors_file": get("actors_file")}))
    if gate:
        # Launch arguments are shared across includes: an argument the gate's launch file declares
        # (params_file, defaulting to gate.yaml) would otherwise be the planner's too. So every include
        # gets its own params_file explicitly.
        gate_args = {"world": world, "robots": robots, "use_sim_time": "true",
                     "params_file": _config("mrs_ethical_gate", "gate.yaml")}
        if start_source:
            gate_args["start_source"] = start_source
        if get("margin"):
            gate_args["margin"] = get("margin")
        RF.update_run_json(run_dir, "gate", {k: str(gate_args[k]) for k in ("start_source", "margin") if k in gate_args})
        actions.append(_include("mrs_ethical_gate", "gate.launch.py", gate_args))
    if planner:
        planner_args = {"world": world, "robots": robots, "use_sim_time": "true",
                        "params_file": planner_params,
                        "log_file": run_dir / RF.LLM_LOG, "run_id": run_dir.name, "episode_id": episode_id}
        for name in ("backend", "model", "fake_script"):
            if get(name):
                planner_args[name] = get(name)
        RF.update_run_json(run_dir, "planner", {k: str(v) for k, v in planner_args.items()
                                                if k not in ("world", "robots", "use_sim_time")})
        actions.append(_include("mrs_llm_planner", "planner.launch.py", planner_args))

    end_on_plan = bool(get("mission")) and yes("end_on_plan")
    if executor:
        # started here, not through its launch file, so the episode can end when it exits
        executor_node = Node(package="mrs_control_cbf", executable="executor_node", name="executor",
                             output="screen", parameters=[{
                                 "world": world, "robots": robots, "use_sim_time": True,
                                 "exit_when_done": end_on_plan, "done_grace_s": float(get("end_grace_s"))}])
        actions.append(executor_node)
        if end_on_plan:
            def _done(event, _context):
                if event.returncode != 0:
                    return [LogInfo(msg=f"[mrs_telemetry] the executor exited with {event.returncode}; "
                                        "the episode keeps running")]
                return [LogInfo(msg="[mrs_telemetry] the robots carried out their plan: stopping the episode"),
                        EmitEvent(event=Shutdown(reason="plan carried out"))]
            actions.append(RegisterEventHandler(OnProcessExit(target_action=executor_node, on_exit=_done)))

    if get("mission"):
        # the coordinator, the telemetry node and the bag recorder must all hear the mission
        listeners = int(planner) + int(events) + 1
        # with the executor, the episode ends when the robots are done (above), not when the plan arrives
        sender_ends = end_on_plan and not executor
        sender = Node(package="mrs_telemetry", executable="send_mission", name="mrs_send_mission",
                      output="screen", parameters=[{
                          "text": get("mission"), "wait_for": listeners,
                          "timeout_s": float(get("mission_timeout_s")), "use_sim_time": False,
                          "wait_for_plan": sender_ends, "grace_s": float(get("end_grace_s")),
                          "team_state_robots": robots if world_state else 0,
                          "team_state_timeout_s": float(get("team_state_timeout_s"))}])
        actions.append(sender)

        def _ended(event, _context):
            if world_state and event.returncode == NO_TEAM_STATE:
                return [LogInfo(msg="[mrs_telemetry] no TeamState with every robot came: the mission was not "
                                    "sent; stopping the episode"),
                        EmitEvent(event=Shutdown(reason="no team state"))]
            if not sender_ends:
                return []
            if event.returncode != 0:   # a broken sender must not end the episode: Ctrl-C or duration will
                return [LogInfo(msg=f"[mrs_telemetry] send_mission exited with {event.returncode}; "
                                    "the episode keeps running")]
            return [LogInfo(msg="[mrs_telemetry] the planning cycle is over: stopping the episode"),
                    EmitEvent(event=Shutdown(reason="planning cycle over"))]
        if sender_ends or world_state:
            actions.append(RegisterEventHandler(OnProcessExit(target_action=sender, on_exit=_ended)))
        actions.append(LogInfo(msg=f"[mrs_telemetry] mission to send: {json.dumps(get('mission'))}"))
    duration = float(get("duration"))
    if duration > 0:
        actions.append(TimerAction(period=duration, actions=[
            LogInfo(msg=f"[mrs_telemetry] {duration:.0f} s are up: stopping the episode"),
            EmitEvent(event=Shutdown(reason="episode duration reached"))]))
    actions.append(LogInfo(msg=f"[mrs_telemetry] when it ends: ros2 run mrs_telemetry check_run {run_dir}"))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=d, description=t) for k, (d, t) in ARGS.items()]
                             + [OpaqueFunction(function=_setup)])
