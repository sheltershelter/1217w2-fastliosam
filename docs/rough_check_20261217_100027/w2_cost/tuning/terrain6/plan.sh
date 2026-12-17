here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 PYTHONPATH=.:$PYTHONPATH W2_PARAMS
sed 's|TSHAstar/sample/path_dp/COLLISION_DISTANCE: 0.65|TSHAstar/sample/path_dp/COLLISION_DISTANCE: 0.50|' "$W2_PARAMS" >terrain6/offline.yaml
for CASE in trial one base; do
 case $CASE in
 trial) domain=73; params=$PWD/terrain6/offline.yaml;;
 one) domain=74; params=$W2_PARAMS;;
 base) domain=75; params=$W2_PARAMS;;
 esac
 ROS_DOMAIN_ID=$domain CASE=$CASE W2_PARAMS=$params python3 -u terrain6/plan.py >terrain6/$CASE.log 2>&1 &
done
wait
