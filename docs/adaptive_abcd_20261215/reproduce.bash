#!/bin/bash
set -eo pipefail
cd "$HOME/ros2_ws"
source bags/w2_140126_env.bash
export H=$(mktemp -d /tmp/abcd.XXXXXXXX) O="$PWD/docs/adaptive_abcd_20261215" C="$PWD/docs/continuous_terrain_replay"
echo "$H"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=181 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR=$H/log PYTHONPATH=$PWD/docs/far_field_p0_p1_20261215:$C/w2_startup_memory_20261214:$C/w2_field_review_20261214:$C/w2_141441_20261214:$PYTHONPATH
sha256sum -c "$O/versions.sha256" --quiet
cp -r src/planning/grid_cost_map "$H/g"
cp -r src/planning/local_planning "$H/p"
python3 "$O/patch.py" "$H/g"
python3 "$O/planner.py"
cmake -S "$H/g" -B "$H/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake --build "$H/build" --parallel 3 --target build_cost_map
cmake -S "$H/p" -B "$H/planner" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$H/planner" --parallel 2 --target curve_replay
ROS_DOMAIN_ID=191 python3 "$C/w2_startup_memory_20261214/split.py" "$H"
ROS_DOMAIN_ID=182 python3 "$O/maps.py" "$H" 141441 &
pid=$!
python3 "$O/maps.py" "$H" 1608
wait "$pid"
python3 "$O/maps.py" "$H" 141441 --stress
python3 "$O/maps.py" "$H" 1608 --repeat
python3 "$O/solve.py" 1608 141441 curves
python3 "$O/results.py" 1608 141441 curves
python3 "$O/trace.py"
cmake --build "$H/build" --parallel 2 --target build_cost_map
python3 "$O/trace_maps_tmp.py" "$H" 1608
python3 "$O/maps.py" "$H" 1608 --guard
python3 "$O/measure.py" 1608 141441 curves repeat guard
python3 "$O/solve.py" guard
python3 "$O/verify.py"
