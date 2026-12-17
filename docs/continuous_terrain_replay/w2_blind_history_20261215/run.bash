#!/usr/bin/env bash
# Run from the workspace on a host with the W2 dependencies and both bags.
# No installation, vehicle driver, controller, or live navigation topics.
set -eo pipefail
cd "$HOME/ros2_ws"
export PYTHONDONTWRITEBYTECODE=1
source bags/w2_140126_env.bash
C=docs/continuous_terrain_replay
O=$C/w2_blind_history_20261215
E=$C/w2_startup_memory_20261214
P=$C/w2_clearance_20261214
D=$C/w2_field_review_20261214
J=$(mktemp -d /tmp/w2_blind.XXXXXXXX)
W="$HOME/.cache/scout-continuous-w2/install"
echo "Temporary directory $J"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=191 ROS_LOG_DIR="$J/log"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/$E:$PWD/$P:$PWD/$D:$PWD/$C/w2_141441_20261214:$PYTHONPATH"
(cd "$W" && find . -type f ! -path '*/__pycache__/*' -print0 | sort -z | xargs -0 sha256sum) > "$J/w2.before"
cmake -S src/planning/grid_cost_map -B "$J/build" -DCMAKE_INSTALL_PREFIX="$J/unused" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$J/build" --parallel 3
ctest --test-dir "$J/build" --output-on-failure
python3 "$E/split.py" "$J"
source "$O/trace.bash"
python3 "$O/extract.py" "$J" main old
python3 "$O/review.py" "$J"
python3 "$O/followup.py" "$J"
cmake -S src/planning/local_planning -B "$J/planner" -DCMAKE_INSTALL_PREFIX="$J/unused" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$J/planner" --parallel 2 --target curve_replay
python3 "$D/fixture.py" "$J/planner"
python3 "$P/driver.py" "$J/planner"
python3 "$E/scoring_driver.py" "$J/planner"
ROS_DOMAIN_ID=197 python3 "$O/planning.py" "$J" "$J/planner/audit"
python3 "$O/validate.py" "$J"
(cd "$W" && sha256sum --quiet --check "$J/w2.before")
