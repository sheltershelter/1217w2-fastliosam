here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 PYTHONPATH=.:$PYTHONPATH W2_PARAMS
domain=93
for c in direct ray probe; do
 ROS_DOMAIN_ID=$domain CASE=$c python3 -u terrain10/extra.py >terrain10/extra_$c.log 2>&1 &
 ((domain++))
done
wait
