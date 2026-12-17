#!/usr/bin/env bash
# Run at the workspace root on a dedicated localhost ROS domain.
set -e
source bags/w2_140126_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=197 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
P="$PWD/docs/continuous_terrain_replay/w2_clearance_20261214"
D="$PWD/docs/continuous_terrain_replay/w2_field_review_20261214"
T=$(mktemp -d)
echo "Temporary directory $T"
B="$T/build/local_planning"
colcon --log-base "$T/log" build --build-base "$T/build" --install-base "$T/install" \
    --packages-select local_planning --allow-overriding local_planning --cmake-target curve_replay \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
python3 "$D/fixture.py" "$B"
python3 "$P/driver.py" "$B"
python3 "$P/replay.py" "$B/clearance_replay" "$T"
python3 "$P/measure.py" "$T"
python3 "$P/gaps.py" "$T"
python3 "$P/plot.py"
