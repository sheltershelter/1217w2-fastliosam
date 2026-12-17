HERE=$(dirname "$(realpath "$0")")
source ~/ros2_ws/bags/w2_fastlio_env.bash
export W2_PARAMS ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1
cd "$HERE"
python3 capture.py
