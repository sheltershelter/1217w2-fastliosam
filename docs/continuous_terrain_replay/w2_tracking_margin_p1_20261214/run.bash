#!/usr/bin/env bash
# Run from ros2_ws on an unused localhost ROS domain. No installed files are replaced.
set -e
source bags/w2_140126_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=197 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
R="$PWD/docs/continuous_terrain_replay/w2_tracking_margin_p1_20261214"
D="$PWD/docs/continuous_terrain_replay/w2_field_review_20261214"
P="$PWD/docs/continuous_terrain_replay/w2_clearance_20261214"
T=$(mktemp -d)
echo "Temporary directory $T"
B="$T/build/local_planning"
python3 "$R/prepare.py" "$T"
PYTHONPATH="$P:$PYTHONPATH" python3 - "$T" <<'PY'
from replay import lines,Path,np,sys
tmp=Path(sys.argv[1])
rows=[]
with (tmp/'frames.txt').open('w') as f:
    for i,(row,line) in enumerate(lines()):
        rows.append(row)
        f.write(str(i)+' '+line+'\n')
assert len(rows)==405
np.savez(tmp/'paths.npz',meta=rows)
PY
colcon --log-base "$T/log" build --build-base "$T/build" --install-base "$T/install" \
    --packages-select local_planning --allow-overriding local_planning --cmake-target curve_replay \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
python3 "$D/fixture.py" "$B"
python3 "$P/driver.py" "$B"
python3 "$R/build.py" "$B"
bash "$R/check.bash" "$T"
bash "$R/execute.bash" "$T"
python3 "$R/summary.py" "$T"
python3 "$R/verify.py" "$T"
