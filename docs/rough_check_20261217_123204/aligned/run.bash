set -e
here="$(cd "$(dirname "$0")" && pwd)"
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export PYTHONPATH=.:$PYTHONPATH ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=83 W2_PARAMS OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 -u build.py
python3 -u terrain9/vote.py
python3 -u verify.py
