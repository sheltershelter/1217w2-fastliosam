here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 PYTHONPATH=.:$PYTHONPATH W2_PARAMS=$PWD/terrain7/offline.yaml
domain=81
for c in "$@"; do
 ROS_DOMAIN_ID=$domain CASE=$c python3 -u terrain8/plan.py >terrain8/$c.log 2>&1 &
 ((domain++))
 if ((domain%3==0));then wait;fi
done
wait
