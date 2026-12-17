#!/usr/bin/env bash
# Offline fixtures only. No colcon install or navigation launch.
set -eo pipefail
cd "$HOME/ros2_ws"
export PYTHONDONTWRITEBYTECODE=1
source bags/w2_140126_env.bash
C=docs/continuous_terrain_replay
E=$C/w2_startup_memory_20261214
P=$C/w2_clearance_20261214
D=$C/w2_field_review_20261214
W="$HOME/.cache/scout-continuous-w2/install"
H=$(mktemp -d /tmp/w2_memory.XXXXXXXX)
echo "Temporary replay directory $H"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=191 ROS_LOG_DIR="$H/log"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/$P:$PWD/$D:$PWD/$C/w2_141441_20261214:$PYTHONPATH"
(cd "$W" && find . -type f ! -path '*/__pycache__/*' -print0 | sort -z | xargs -0 sha256sum) > "$H/w2.before"
cmake -S src/planning/grid_cost_map -B "$H/build" -DCMAKE_INSTALL_PREFIX="$H/install" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$H/build" --parallel 3
ctest --test-dir "$H/build" --output-on-failure
python3 "$E/split.py" "$H"
python3 "$E/map_ab.py" "$H" --empty-ground
python3 "$E/map_ab.py" "$H"
python3 "$E/inspect_maps.py" "$H"
python3 "$E/evidence.py" "$H"
ROS_DOMAIN_ID=196 python3 "$C/w2_history_20261212/replay.py" "$H/build/build_cost_map" \
  "$HOME/bags_tmp/w2_align_20261211_1608/w2_align_20261211_1608_0.db3" "$H/history" \
  --previous-motion "$W/grid_cost_map/lib/grid_cost_map/build_cost_map" --full-history
ROS_DOMAIN_ID=196 python3 "$E/history_gate.py" "$H"
cmake -S src/planning/local_planning -B "$H/planner" -DCMAKE_INSTALL_PREFIX="$H/unused" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$H/planner" --parallel 2 --target curve_replay
python3 "$D/fixture.py" "$H/planner"
python3 "$P/driver.py" "$H/planner"
python3 "$E/scoring_driver.py" "$H/planner"
python3 "$E/scoring.py" "$H" prepare
ROS_DOMAIN_ID=197 "$H/planner/audit" --ros-args --params-file bags/W2_navigation_20261214_141441_context/navigation_params.yaml \
  -p use_sim_time:=true -r /local_planning/obstacle_speed_limit:=/offline_memory/unused \
  --log-level error < "$H/in" > "$H/results"
python3 "$E/scoring.py" "$H" analyze
python3 "$E/report.py" "$H"
(cd "$W" && sha256sum --quiet --check "$H/w2.before")
