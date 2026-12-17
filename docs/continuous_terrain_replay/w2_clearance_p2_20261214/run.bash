#!/usr/bin/env bash
# Replay offline only, on a dedicated localhost ROS domain.
set -e
ulimit -c 0
source bags/w2_140126_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=197 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
unset HISTORIC P2_ONLY_EDGE WALL_TEST CURVE_CYCLES
S="$PWD/docs/continuous_terrain_replay"
D="$S/w2_field_review_20261214"
P="$S/w2_clearance_20261214"
R="$S/w2_tracking_margin_p1_20261214"
V="$S/w2_clearance_p2_20261214"
T=$(mktemp -d)
echo "Temporary directory $T"
B="$T/build/local_planning"
python3 "$R/prepare.py" "$T"
python3 "$V/prepare_inputs.py" "$T"
colcon --log-base "$T/log" build --build-base "$T/build" --install-base "$T/install" \
    --packages-select local_planning --allow-overriding local_planning --cmake-target curve_replay \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
python3 "$D/fixture.py" "$B"
python3 "$P/driver.py" "$B"
python3 "$R/build.py" "$B"
python3 "$V/build.py" "$B"
c++ -std=c++17 -O2 -I"$R" -Isrc/planning/local_planning/include "$V/test.cpp" -o "$B/test_p2"
"$B/test_p2" > "$V/checks.txt"
bash "$V/execute.bash" "$T"
python3 "$V/analyze_p2.py" "$T"
python3 "$V/verify.py"
