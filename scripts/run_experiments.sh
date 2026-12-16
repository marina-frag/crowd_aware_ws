#!/usr/bin/env bash
# Experiment runner, one mode per protocol step (doc/input3.md), then metrics.
#
#   bash ~/crowd_aware_ws/scripts/run_experiments.sh deviation [seeds...]  # step 1: path deviation (auto)
#   bash ~/crowd_aware_ws/scripts/run_experiments.sh jump      [seeds...]  # step 2: jump sweep, dynamic_split tracking
#   bash ~/crowd_aware_ws/scripts/run_experiments.sh tune      [seeds...]  # step 3.1: tau and beta, open + walls
#     TUNE_VALUES="tau:0.1 tau:0.2 tau:0.3 beta:0.05 beta:0.2 beta:0.4 eps:0.1 eps:0.15", TUNE_CONDITIONS="scenario:density:path ...",
#     seeds 101..105; STEP_NAME=tune_test keeps test runs out of the tune list
#   JUMP=0.3 bash ~/crowd_aware_ws/scripts/run_experiments.sh compare [seeds...]  # step 3: fixed vs tracking, sim
#   JUMP=0.3 bash ~/crowd_aware_ws/scripts/run_experiments.sh scand                # step 4: 3 methods, SCAND
#   JUMP=0.3 bash ~/crowd_aware_ws/scripts/run_experiments.sh broad   [seeds...]  # step 6: all scenarios
#
# Defaults (override with the environment variables):
#   deviation: SCENARIOS="open_area" (no obstacles near the path) DENSITIES="medium"
#              PATHS="line s_curve hard_curve", seeds 1 2 3
#   jump:      SCENARIOS="dense_crowd dense_static" DENSITIES="sparse medium dense" PATHS="line"
#              JUMPS="0.1 0.2 0.3 0.5 0.7 1.0", seeds 101..105 (tuning seeds, never reused in compare)
#   compare:   CONDITIONS (scenario:path, all at medium density; input3.md decision N), seeds 1..10;
#              JUMP required (the step-2 result). 13 conditions x 2 methods x 10 seeds = 260 runs
#   broad:     every scenario in config/scenarios, medium, line, seeds 11..60 (1..10 are in compare);
#              JUMP required
# Methods (deviation, compare, broad): METHODS="fixed tracking" (add "upstream" for
#   dynamic_split upstream); scand always runs all three.
#   fixed = fixed_dwal | upstream = dynamic_dwal dynamic_split upstream | tracking = ... tracking
# VIEW=1 opens RViz for every simulation run (desired path cyan, executed path orange).
# Each simulation run: start headless, start the recorder (the autonomous reference waits
# for it, so the bag holds the whole run), record $RECORD_S s (default 110), stop.
# A run whose reference never started, whose lifecycle nodes did not all activate, whose
# HuNav humans were not loaded, or whose reference did not start at the fixed simulator time
# (config/evaluation.json autonomous_start_sim_s) is moved to rosbags_failed/ and repeated (up to 3x);
# the batch stops if the iwalk_dwal image changes while it runs.
# Logs: ~/crowd_aware_ws/rosbags/results/experiment_logs/. Every successful run is listed in
# rosbags/results/steps/<mode>.txt (metrics_summary.py --step <mode> summarises only those). Ctrl-C stops (the yaml is restored).
set -uo pipefail
WS=$HOME/crowd_aware_ws; SCAND=$HOME/scand_ws
YAML=$WS/src/crowd_aware_simulation/config/experiment.yaml
LOGS=$WS/rosbags/results/experiment_logs; mkdir -p "$LOGS"
STEPS=$WS/rosbags/results/steps  # one list of run directories per mode
SEMANTICS=${SEMANTICS:-off}; RECORD_S=${RECORD_S:-110}
RVIZ=false; [[ ${VIEW:-0} == 1 ]] && RVIZ=true
mode=${1:-}; shift || true
case "$mode" in
  deviation) d_sc="open_area"; d_den="medium"; d_path="line s_curve hard_curve"; d_seeds="1 2 3";;
  jump)      d_sc="dense_crowd dense_static"; d_den="sparse medium dense"; d_path="line"; d_seeds="101 102 103 104 105";;
  tune)      d_sc="-"; d_den="-"; d_path="-"; d_seeds="101 102 103 104 105";;
  compare)   d_sc="-"; d_den="medium"; d_path="-"; d_seeds="$(seq -s ' ' 1 10)";;
  broad)     d_sc="$(ls "$WS"/src/crowd_aware_simulation/config/scenarios/*.yaml | xargs -n1 basename | sed 's/\.yaml$//' | tr '\n' ' ')"
             d_den="medium"; d_path="line"; d_seeds="$(seq -s ' ' 11 60)";;
  scand) ;;
  *) sed -n '2,29p' "$0"; exit 2;;
esac
SCENARIOS=${SCENARIOS:-${d_sc:-}}; DENSITIES=${DENSITIES:-${d_den:-}}; PATHS=${PATHS:-${d_path:-}}
seeds=(${@:-${d_seeds:-}})
if [[ $mode == compare || $mode == broad || $mode == scand ]] && [[ -z ${JUMP:-} ]]; then
  echo "JUMP is required for $mode (the value chosen in step 2)"; exit 2
fi
original=$(grep -E '^    (correspondence|length_jump_threshold): ' "$YAML")
restore(){
  while IFS= read -r line; do key=${line%%:*}; sed -i "s/^$key: .*/$line/" "$YAML"; done <<< "$original"
  docker stop -t 15 iwalk_dwal scand_dwal >/dev/null 2>&1; }
trap 'echo; echo "interrupted"; restore; exit 130' INT TERM
# One image for the whole batch (a rebuild mid-batch would mix code versions).
IMAGE=$(docker image inspect --format '{{.Id}}' iwalk_dwal:latest 2>/dev/null) || { echo 'no iwalk_dwal image: bash scripts/run_dwal_cafe.sh build'; exit 2; }
echo "$(date -Is) $mode image=$IMAGE" >> "$LOGS/batches.log"

START_TOLERANCE_S=${START_TOLERANCE_S:-0.5}
run_validity(){  # sim log -> "ok" or the reasons, separated by '+'
  local log=$1 reasons=() failed sent received late
  failed=$(grep -a -c 'Failed to call service get_agents' "$log" 2>/dev/null); failed=${failed:-0}
  sent=$(grep -a -oP 'Sending \K[0-9]+(?= agents to agent_manager)' "$log" 2>/dev/null | head -1)
  received=$(grep -a -oP 'hunav_agent_manager\]: Agents received: \K[0-9]+' "$log" 2>/dev/null | head -1)
  late=$(grep -a -oP 'Reference start: sim t=[0-9.]+ s \(target [0-9.]+ s, late \K[0-9.]+' "$log" 2>/dev/null | head -1)
  (( failed > 0 )) && reasons+=(get_agents_failed)
  [[ -z $sent ]] && reasons+=(no_agents_sent)
  [[ -n $sent && ${received:-x} != "$sent" ]] && reasons+=("agents_received_${received:-none}_of_$sent")
  if [[ -z $late ]]; then reasons+=(no_reference_start_line)
  elif awk -v l="$late" -v t="$START_TOLERANCE_S" 'BEGIN{exit !(l > t)}'; then reasons+=("reference_late_${late}s"); fi
  if (( ${#reasons[@]} )); then (IFS=+; echo "${reasons[*]}"); else echo ok; fi
}
param_warnings(){  # bag dir, tag: a parameter dump that is not YAML parameters goes to warnings.log
  local f
  for f in "$1"/*_parameters.yaml; do
    [[ -e $f ]] || { echo "$(date -Is) $2 no parameter dumps in $(basename "$1")" >> "$LOGS/warnings.log"; return; }
    grep -q 'ros__parameters' "$f" || echo "$(date -Is) $2 $(basename "$1")/$(basename "$f"): $(head -c 120 "$f" | tr '\n' ' ')" >> "$LOGS/warnings.log"
  done
}

sim_run(){  # scenario density path controller variant correspondence jump seed
  # Retries a run whose reference never started (infrastructure failure, not a controller
  # result): DDS can drop a lifecycle response at startup, so controller_server stays
  # inactive, every reference goal is rejected and the robot never moves. The failed run
  # goes to rosbags_failed/ (kept, excluded from the analysis) and is listed in failed_runs.log.
  local attempt marker bag rejected started active inactive
  for attempt in 1 2 3; do
    marker=$(mktemp); sim_run_once "$@"
    local tag="${1}_${2}_${3}_${5}_${6}${7:+_j$7}${RUN_EXTRA:-}_${SEMANTICS}_seed${8}"
    rejected=$(grep -a -c 'Reference goal rejected' "$LOGS/sim_$tag.log" 2>/dev/null); rejected=${rejected:-0}
    # Every lifecycle manager that starts a bringup must report its nodes active. If one does
    # not (e.g. velocity_smoother / collision_monitor never activated), the controller computes
    # commands but the robot never moves: 4 of the 180 step-2 runs, caught by nothing else.
    started=$(grep -a -c 'Starting managed nodes bringup' "$LOGS/sim_$tag.log" 2>/dev/null); started=${started:-0}
    active=$(grep -a -c 'Managed nodes are active' "$LOGS/sim_$tag.log" 2>/dev/null); active=${active:-0}
    inactive=$(( started > active ? started - active : 0 ))
    bag=$(find "$WS/rosbags" -maxdepth 1 -mindepth 1 -type d -newer "$marker" -name '*_seed*' | head -1); rm -f "$marker"
    # Run validity (doc/input4.md, "runs without the scenario human"): a run is repeated if
    #  - HuNav started without its humans: the plugin's get_agents call failed, or the agent
    #    manager received fewer agents than the world generator sent (36 step-3 runs had none);
    #  - the reference did not start at the fixed simulator time (reference_task.py logs
    #    "Reference start: sim t=.. s (target .. s, late .. s)"; late > START_TOLERANCE_S).
    # The parameter dumps are only checked (warnings.log), not repeated: they verify, they
    # do not change the run (offline metrics use the requested run/*.yaml).
    validity=$(run_validity "$LOGS/sim_$tag.log")
    [[ -n $bag ]] && param_warnings "$bag" "$tag"
    if (( rejected <= 25 && inactive == 0 && started > 0 )) && [[ -n $bag && $validity == ok ]]; then
      # step manifest: metrics_summary.py --step $mode reads only the runs listed here
      mkdir -p "$STEPS"; basename "$bag" >> "$STEPS/${STEP_NAME:-$mode}.txt"; return; fi
    echo "  attempt $attempt failed (reference goal rejected ${rejected}x, lifecycle managers not active: $inactive of $started, validity: $validity, bag: ${bag:-none}); retrying"
    echo "$(date -Is) $tag attempt=$attempt rejected=$rejected inactive=$inactive/$started validity=$validity bag=$(basename "${bag:-none}")" >> "$LOGS/failed_runs.log"
    cp "$LOGS/sim_$tag.log" "$LOGS/sim_${tag}_failed$attempt.log" 2>/dev/null
    if [[ -n $bag ]]; then
      mkdir -p "$WS/rosbags_failed"
      docker run --rm -v "$WS:/ws" iwalk_dwal:latest bash -c "mv '/ws/rosbags/$(basename "$bag")' /ws/rosbags_failed/" >/dev/null 2>&1
    fi
  done
  echo "  giving up after 3 attempts: $tag"
}

sim_run_once(){  # scenario density path controller variant correspondence jump seed
  local sc=$1 den=$2 path=$3 ctl=$4 var=$5 corr=$6 jump=$7 seed=$8
  local tag="${sc}_${den}_${path}_${var}_${corr}${jump:+_j$jump}${RUN_EXTRA:-}_${SEMANTICS}_seed${seed}"
  # stop cleanly before the disk fills up (a run is ~50 MB; a full disk breaks the recorder)
  local free_gb; free_gb=$(df -BG --output=avail "$WS/rosbags" | tail -1 | tr -dc 0-9)
  if (( free_gb < ${MIN_FREE_GB:-3} )); then
    echo "only ${free_gb} GB free on the disk; stopping before $tag (free space and rerun the missing runs)"
    restore; exit 1
  fi
  if [[ $(docker image inspect --format '{{.Id}}' iwalk_dwal:latest 2>/dev/null) != "$IMAGE" ]]; then
    echo "iwalk_dwal image changed during the batch; stopping (do not mix code versions)"; restore; exit 1
  fi
  echo "$(date +%T) SIM $tag"
  (cd "$WS" && SCENARIO=$sc DENSITY=$den PATH_SHAPE=$path REFERENCE_MODE=autonomous WAIT_FOR_RECORDER=true \
     HEADLESS=true GUI=false RVIZ=$RVIZ DWAL_VARIANT=$var CORRESPONDENCE=$corr JUMP=$jump SPLIT_METHOD=${RUN_SPLIT:-} BETA=${RUN_BETA:-} EPS=${RUN_EPS:-} \
     script -qec "bash scripts/run_dwal_cafe.sh run $ctl $SEMANTICS $seed" "$LOGS/sim_$tag.log" >/dev/null 2>&1) &
  local i; for i in $(seq 1 120); do docker exec iwalk_dwal true 2>/dev/null && break; sleep 1; done
  if ! docker exec iwalk_dwal true 2>/dev/null; then echo "  simulation did not start, see $LOGS/sim_$tag.log"; wait; return; fi
  sleep 4
  (cd "$WS" && script -qec "bash scripts/run_dwal_cafe.sh record $ctl $SEMANTICS $seed --scenario $sc" \
     "$LOGS/rec_$tag.log" >/dev/null 2>&1) &
  sleep "$RECORD_S"
  docker exec iwalk_dwal pkill -INT -f experiment.py 2>/dev/null; sleep 10
  docker stop -t 20 iwalk_dwal >/dev/null 2>&1; wait
}

methods(){  # scenario density path seed: the compared methods ($METHODS)
  local m; for m in ${METHODS:-fixed tracking}; do case "$m" in
    fixed)    sim_run "$1" "$2" "$3" fixed_dwal fixed upstream "" "$4";;
    upstream) sim_run "$1" "$2" "$3" dynamic_dwal dynamic_split upstream "${JUMP:-}" "$4";;
    tracking) sim_run "$1" "$2" "$3" dynamic_dwal dynamic_split tracking "${JUMP:-}" "$4";;
    changepoint)  # step 3.1: BETA required; use STEP_NAME=compare_cp to keep the step-3 list intact
      [[ -n ${BETA:-} ]] || { echo "BETA is required for changepoint"; restore; exit 2; }
      RUN_SPLIT=change_point; RUN_BETA=$BETA; RUN_EXTRA=_cp$BETA
      sim_run "$1" "$2" "$3" dynamic_dwal dynamic_split tracking "" "$4"
      RUN_SPLIT=; RUN_BETA=; RUN_EXTRA=;;
    dbscan)  # step 3.1: EPS required; use STEP_NAME=compare_db to keep the step-3 list intact
      [[ -n ${EPS:-} ]] || { echo "EPS is required for dbscan"; restore; exit 2; }
      RUN_SPLIT=dbscan; RUN_EPS=$EPS; RUN_EXTRA=_db$EPS
      sim_run "$1" "$2" "$3" dynamic_dwal dynamic_split tracking "" "$4"
      RUN_SPLIT=; RUN_EPS=; RUN_EXTRA=;;
    *) echo "unknown method $m (fixed|upstream|tracking|changepoint|dbscan)"; exit 2;;
  esac; done
}

scand_run(){  # controller correspondence (SCAND reads config/experiment.yaml)
  local tag="scand_$1_$2_j${JUMP}"
  echo "$(date +%T) SCAND $tag"
  sed -i "s/^    correspondence: .*/    correspondence: $2/; s/^    length_jump_threshold: .*/    length_jump_threshold: $JUMP/" "$YAML"
  (cd "$SCAND" && script -qec "./scand/scripts/scand.sh run $1" "$LOGS/$tag.log" >/dev/null 2>&1) &
  local i; for i in $(seq 1 720); do grep -q 'SCAND recording finished' "$LOGS/$tag.log" 2>/dev/null && break; sleep 5; done
  docker kill -s INT scand_dwal >/dev/null 2>&1; sleep 12
  docker stop -t 10 scand_dwal >/dev/null 2>&1; wait
}

# Step 3 conditions (scenario:path shape), all at medium density (input3.md decision N).
CONDITIONS=${CONDITIONS:-"dense_crowd:hard_curve dense_static:hard_curve dense_static:hard_curve_1m open_area:hard_curve crossing:line
  group_blocking:line group_blocking:detour_left doorway:side_approach doorway:u_turn narrow_corridor:keep_right junction:left_turn
  junction:straight_right cafe:between_tables"}
if [[ $mode == compare ]]; then
  for seed in "${seeds[@]}"; do for c in $CONDITIONS; do methods "${c%%:*}" medium "${c#*:}" "$seed"; done; done
fi
if [[ $mode == tune ]]; then
  # Step 3.1: open cells of step 2 + the 6 conditions with walls of step 3
  TUNE_CONDITIONS=${TUNE_CONDITIONS:-"dense_crowd:sparse:line dense_crowd:medium:line dense_crowd:dense:line
    dense_static:sparse:line dense_static:medium:line dense_static:dense:line
    doorway:medium:side_approach doorway:medium:u_turn narrow_corridor:medium:keep_right
    junction:medium:left_turn junction:medium:straight_right cafe:medium:between_tables"}
  TUNE_VALUES=${TUNE_VALUES:-"tau:0.1 tau:0.2 tau:0.3 beta:0.05 beta:0.2 beta:0.4 eps:0.1 eps:0.15"}
  for seed in "${seeds[@]}"; do for c in $TUNE_CONDITIONS; do
    IFS=: read -r sc den path <<< "$c"
    for v in $TUNE_VALUES; do case "${v%%:*}" in
      tau)  RUN_SPLIT=jump; RUN_BETA=; RUN_EPS=; RUN_EXTRA=
            sim_run "$sc" "$den" "$path" dynamic_dwal dynamic_split tracking "${v#*:}" "$seed";;
      beta) RUN_SPLIT=change_point; RUN_BETA=${v#*:}; RUN_EPS=; RUN_EXTRA=_cp${v#*:}
            sim_run "$sc" "$den" "$path" dynamic_dwal dynamic_split tracking "" "$seed";;
      eps)  RUN_SPLIT=dbscan; RUN_BETA=; RUN_EPS=${v#*:}; RUN_EXTRA=_db${v#*:}
            sim_run "$sc" "$den" "$path" dynamic_dwal dynamic_split tracking "" "$seed";;
      *) echo "unknown value $v (tau:x, beta:x or eps:x)"; restore; exit 2;;
    esac; done
  done; done
fi
for seed in "${seeds[@]}"; do
  [[ $mode == compare || $mode == tune ]] && break
  for sc in $SCENARIOS; do for den in $DENSITIES; do for path in $PATHS; do
    case "$mode" in
      deviation|broad) methods "$sc" "$den" "$path" "$seed";;
      jump) for j in ${JUMPS:-0.1 0.2 0.3 0.5 0.7 1.0}; do
              sim_run "$sc" "$den" "$path" dynamic_dwal dynamic_split tracking "$j" "$seed"; done;;
    esac
  done; done; done
done
if [[ $mode == scand ]]; then
  scand_run fixed_dwal upstream
  scand_run dynamic_dwal upstream
  scand_run dynamic_dwal tracking
fi
restore
echo "$(date +%T) done. Metrics:"
if [[ $mode == deviation ]]; then
  echo "  python3 $WS/scripts/metrics_summary.py --metrics path_deviation --evaluate"
else
  echo "  python3 $WS/scripts/metrics_summary.py $WS/rosbags $SCAND/results --step ${STEP_NAME:-$mode} --evaluate --markdown $WS/rosbags/results/summary_$mode.md --csv $WS/rosbags/results/summary_$mode.csv"
fi
