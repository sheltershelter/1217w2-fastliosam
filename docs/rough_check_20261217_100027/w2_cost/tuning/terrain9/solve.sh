here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 PYTHONPATH=.:$PYTHONPATH
domain=98
for c in "$@";do
 case $c in
 ref) pat="";;
 lat*) pat="s|LATERAL_SAMPLE_SPACING: .*|LATERAL_SAMPLE_SPACING: 0.${c#lat}|";;
 long*) pat="s|LONGITUDIAL_SAMPLE_SPACING: .*|LONGITUDIAL_SAMPLE_SPACING: 0.${c#long}|";;
 int*) pat="s|S_INTERVAL: .*|S_INTERVAL: ${c#int}.0|";;
 check*) pat="s|BOUND_CHECK_INTERVAL: .*|BOUND_CHECK_INTERVAL: 0.${c#check}|";;
 trav*) pat="s|TRAV_COST_K: .*|TRAV_COST_K: ${c#trav}.0|";;
 esac
 sed "$pat" terrain7/offline.yaml >terrain9/s$c.yaml
 ROS_DOMAIN_ID=$domain CASE=s$c W2_PARAMS=$PWD/terrain9/s$c.yaml python3 -u terrain9/solve.py >terrain9/s$c.log 2>&1 &
 ((domain++))
 if ((domain%3==0));then wait;fi
done
wait
