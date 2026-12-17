uint8 BLOCKED=0
uint8 NORMAL=1
uint8 INS_GAP=2
uint8 START_ALIGNMENT=3

uint8 mode
builtin_interfaces/Time issued_at
builtin_interfaces/Time valid_until
# In NORMAL, this also permits a brief handover if tracking sees the gap first.
# Zero means the planner has no verified fallback pose and inputs.
builtin_interfaces/Time fallback_valid_until
builtin_interfaces/Time goal_stamp
# START_ALIGNMENT only: this slot is the map-frame rotation target (pose
# orientation), fixed center (position) and checked costmap stamp (header).
# All other modes retain the original NDT fallback pose semantics.
geometry_msgs/PoseStamped ndt_pose
