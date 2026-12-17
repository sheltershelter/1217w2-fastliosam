#!/usr/bin/env bash
set -e
test "$ROS_LOCALHOST_ONLY" = 1 && test "$ROS_DOMAIN_ID" = 197 || exit 2
T="$1"
CMD=("$T/build/local_planning/p1_replay" --ros-args --params-file bags/W2_navigation_20261214_141441_context/navigation_params.yaml -p use_sim_time:=true -r /local_planning/obstacle_speed_limit:=/offline_curve/unused --log-level error)
WALL_TEST=1 "${CMD[@]}" > "$T/wall_p1.csv"
"${CMD[@]}" < "$T/frames.txt" > "$T/fresh.out"
HISTORIC=1 "${CMD[@]}" < "$T/old_inputs.txt" > "$T/history.out"
wc -l "$T/"{fresh.out,history.out,wall_p1.csv}
