here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71 W2_PARAMS
for CASE in A B C D E E_review; do echo "$CASE"; CASE="$CASE" python3 terrain5/verify.py || exit 1; done
