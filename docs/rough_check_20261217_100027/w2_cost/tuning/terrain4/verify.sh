here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 W2_PARAMS
python3 terrain4/verify.py
