#!/usr/bin/env bash
# Run from the workspace root after building the isolated test binaries.
set -eu
[[ ${ROS_DOMAIN_ID:-} == 197 && ${ROS_LOCALHOST_ONLY:-} == 1 ]] || exit 2
w=$(realpath "$1")
args=(--ros-args --params-file src/common/config/scout_mini_continuous_trial.yaml
      --params-file src/common/config/scout_mini_curvature_trial.yaml -p use_sim_time:=true
      -r /local_planning/curve_profiled_path:=/offline_curve/profile --log-level error)
export CURVE_CYCLES=1 CURVE_FEEDBACK=1
"$w/build/tracking/test_curve_control" "${args[@]}" -r /cmd_vel:=/offline_curve/cmd -r /brake:=/offline_curve/brake &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
"$w/build/local_planning/curve_replay" "${args[@]}"
wait "$pid"
trap - EXIT
