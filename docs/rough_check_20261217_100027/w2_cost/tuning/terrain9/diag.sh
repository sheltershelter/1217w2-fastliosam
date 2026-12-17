here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 PYTHONPATH=.:$PYTHONPATH
domain=94
for c in ref lat25 long4; do
 ROS_DOMAIN_ID=$domain CASE=d$c W2_PARAMS=$PWD/terrain9/$c.yaml python3 -u terrain9/diag.py >terrain9/d$c.log 2>&1 &
 ((domain++))
done
wait
