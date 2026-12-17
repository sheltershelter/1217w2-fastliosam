#!/usr/bin/env bash
# Launch only local test executables on a dedicated domain, from the workspace root.
set -e
source bags/w2_140126_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=197 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
D="$PWD/docs/continuous_terrain_replay/w2_field_review_20261214"
T=$(mktemp -d)
echo "Working directory $T"
BIN="$(ros2 pkg prefix global_planning)/lib/global_planning/global_planning"
for a in none corridor soft both static_both; do
    opts=()
    case "$a" in none|soft) opts+=(--single-corridor);; esac
    case "$a" in soft|both|static_both) opts+=(--soft);; esac
    if [[ $a = static_both ]]; then opts+=(--static); fi
    mkdir -p "$T/$a"
    (cd "$T/$a" && python3 "$D/global_ab.py" "$BIN" "${opts[@]}")
done
colcon --log-base "$T/log" build --build-base "$T/build" --install-base "$T/install" \
    --packages-select local_planning --allow-overriding local_planning --cmake-target curve_replay \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
python3 "$D/fixture.py" "$T/build/local_planning"
python3 "$D/local_ab.py" "$T/build/local_planning/normals_replay"
python3 "$D/review.py" "$T"
python3 "$D/plot.py"
