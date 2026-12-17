#!/usr/bin/env bash
set -e
ulimit -c 0
test "$ROS_LOCALHOST_ONLY" = 1 && test "$ROS_DOMAIN_ID" = 197 || exit 2
T="$1"
CMD=("$T/build/local_planning/p2_replay" --ros-args --params-file bags/W2_navigation_20261214_141441_context/navigation_params.yaml -p use_sim_time:=true -r /local_planning/obstacle_speed_limit:=/offline_curve/unused --log-level error)
WALL_TEST=1 "${CMD[@]}" > "$T/p2_walls.csv"
"${CMD[@]}" < "$T/p2_field.txt" > "$T/p2_field.out"
HISTORIC=1 "${CMD[@]}" < "$T/p2_other.txt" > "$T/p2_other.out"
wc -l "$T/"p2*.out
