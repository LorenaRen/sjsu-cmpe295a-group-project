#!/usr/bin/env zsh
# The whole chain in one command: simulation (Module 2) + world state (Module 3) + LLM planner (Module 4)
# + gate (Module 5) + recorder (Module 7), on narrow_aisle with two robots that swap rooms.
#
#   demo/run_demo.sh                 # scripted dialogue (both robots enter the aisle at once) + real
#                                    # phi3.5 replanning: the gate rejects, the LLM replans
#   demo/run_demo.sh live            # real phi3.5 dialogue + real replanning (slower, less predictable)
#   demo/run_demo.sh scripted <run_dir>
#
# The run folder goes to ~/mrs-demo-runs/<mode>_<date-time> by default, not into the repository: the
# repository sits on the Desktop, which iCloud syncs on this Mac, and syncing a run's bag (tens of MB)
# while phi3.5 runs slowed every LLM call down (fileproviderd busy, 12-02).
#
# Needs, in this terminal: conda activate mrs-ethics; cd code/mrs-ethics; source install/setup.zsh
# and Ollama running with phi3.5 pulled (ollama serve; ollama pull phi3.5).
# The gate runs every rule (rules_all.yaml) with start_source team_state and margin 3.0 (the team_state
# error budget in gate.yaml); the planner uses demo/planner_demo.yaml. The episode ends by itself once the
# robots get a plan (APPROVE, or FALLBACK when none was approved), 3000 s at most. Ctrl-C stops it cleanly.
# At the end: check_run, a summary of every attempt, and the run folder's path.
set -u

HERE=${0:A:h}
WS=${HERE:h}
MODE=${1:-scripted}
MISSION="robot_a: go to room_e. robot_b: go to room_w."
MODEL=phi3.5

case $MODE in
  # quoted: in a zsh assignment, "=word" after a colon would be expanded to a command's path
  scripted) FAKE=("fake_script:=narrow_aisle_reject") ;;
  live) FAKE=() ;;
  *) print -u2 "usage: $0 [scripted|live] [run_dir]"; exit 2 ;;
esac

if ! command -v ros2 > /dev/null || ! ros2 pkg prefix mrs_telemetry > /dev/null 2>&1; then
  print -u2 "The workspace is not sourced: conda activate mrs-ethics && cd $WS && source install/setup.zsh"
  exit 1
fi
# A script runs in a new zsh, and macOS strips DYLD_* from its environment: without sourcing the
# workspace again here, every node that loads mrs_msgs fails ("Library not loaded: @rpath/libmrs_msgs...").
# (colcon's setup scripts read unset variables: not under set -u)
set +u; source $WS/install/setup.zsh; set -u

if ! curl -sf localhost:11434/api/version > /dev/null; then
  print -u2 "Ollama is not running: start it with 'ollama serve' (or 'brew services start ollama')"
  exit 1
fi
if ! curl -sf localhost:11434/api/tags | grep -q "\"$MODEL"; then
  print -u2 "Ollama has no $MODEL: ollama pull $MODEL"
  exit 1
fi

RUN=${2:-$HOME/mrs-demo-runs/${MODE}_$(date +%Y%m%d-%H%M%S)}
RUN=${RUN:A}
mkdir -p $RUN
GATE_SHARE=$(ros2 pkg prefix mrs_ethical_gate)/share/mrs_ethical_gate

# Load the model before the episode, so its first LLM call does not pay for that. Same num_ctx and
# keep_alive as the planner's calls (planner_demo.yaml num_ctx; the replanner's ollama_client): with a
# different num_ctx, Ollama loads the model again on the first real call (21-26 s on 12-02).
print "Loading $MODEL into Ollama ..."
t=$SECONDS
curl -sf localhost:11434/api/generate -d "{\"model\": \"$MODEL\", \"prompt\": \"ok\", \"stream\": false, \"keep_alive\": \"30m\", \"options\": {\"num_predict\": 1, \"num_ctx\": 8192}}" > /dev/null \
  || { print -u2 "Ollama could not load $MODEL"; exit 1; }
print "  loaded in $(( SECONDS - t )) s"

print "Run folder: $RUN"
START=$SECONDS
ros2 launch mrs_telemetry episode.launch.py \
  "world:=narrow_aisle" "robots:=2" "world_state:=true" "margin:=3.0" \
  "rules_file:=$GATE_SHARE/config/rules_all.yaml" \
  "planner_params_file:=$HERE/planner_demo.yaml" \
  "mission:=$MISSION" "duration:=3000" "run_dir:=$RUN" $FAKE 2>&1 | tee $RUN/launch.log
LAUNCH_EXIT=${pipestatus[1]}
ELAPSED=$(( SECONDS - START ))

ros2 run mrs_telemetry check_run $RUN > $RUN/check_run.txt 2>&1
CHECK_EXIT=$?
print "\n================ summary ================"
python3 $HERE/summarize.py $RUN | tee $RUN/summary.txt
print "\nLaunch: exit $LAUNCH_EXIT, ${ELAPSED} s wall clock (Gazebo start-up included)"
print "check_run: exit $CHECK_EXIT (details in $RUN/check_run.txt)"
print "Run folder: $RUN"
