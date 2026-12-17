cd "$HOME/ros2_ws" || return 1
source /opt/ros/humble/setup.bash && source install/setup.bash && source "$HOME/.cache/scout-continuous-w2/install/local_setup.bash" || return 1
export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix running)/share/running/config/navigation_fastdds.xml"
W2_PARAMS="$(ros2 pkg prefix common)/share/common/config/scout_mini_continuous_trial.yaml"
FIELD_MAP="$HOME/ros2_ws/src/map/2026-12-14_140126_W2_online/2026-12-14_14-01-26.pcd"
W2_ARGS=(map_file:="$FIELD_MAP" navigation_params_file:="$W2_PARAMS")
test -s "$FIELD_MAP" && test -s "$W2_PARAMS" && test -s "$FASTRTPS_DEFAULT_PROFILES_FILE"
