#!/usr/bin/env bash
set -e
ulimit -c 0
R="$(dirname "$0")"
T="$1"
B="$T/build/local_planning"
c++ -std=c++17 -O2 -Isrc/planning/local_planning/include "$R/test.cpp" "$B/libfrenet_lattice.a" "$(ros2 pkg prefix global_planning)/lib/libglobal_planning_curves.a" -o "$B/test_p1"
"$B/test_p1" > "$R/checks.txt"
cat "$R/checks.txt"
"$B/curve_replay" --ros-args --params-file bags/W2_navigation_20261214_141441_context/navigation_params.yaml -p use_sim_time:=true -r /local_planning/obstacle_speed_limit:=/offline_curve/unused --log-level error < "$T/old_inputs.txt" > "$T/reference.out"
