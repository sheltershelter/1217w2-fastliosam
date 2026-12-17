here=$PWD
source ~/ros2_ws/bags/w2_fastlio_env.bash
cd "$here"
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
one(){
 mkdir -p "$1"
 (cd "$1"
 sed "s/global_lethal_min_elevated_points: 4/global_lethal_min_elevated_points: $3/;s/global_inflation_radius: 0.4/global_inflation_radius: $4/;s/terrain_height_lethal_m: 0.15/terrain_height_lethal_m: $5/" "$W2_PARAMS" > params.yaml
 sed "s|../../height_abcd|../../../height_abcd|;s/os.killpg(p.pid,signal.SIGINT)/p.send_signal(signal.SIGINT)/" ../../B/capture.py >capture.py
 ROS_DOMAIN_ID=$2 W2_PARAMS=$PWD/params.yaml python3 capture.py >output.log)
}
one raw 65 4 0.0 0.15 &
one pts8 66 8 0.4 0.15 &
one pts16 67 16 0.4 0.15 &
one h18 68 4 0.4 0.18 &
wait
