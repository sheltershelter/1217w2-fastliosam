# Atomic trajectory and command envelope for the opt-in curve trial.
# Normal trajectories and empty stops carry zero limits and slow_curve=false.
common/SpeedProfiledPath trajectory
bool slow_curve
float64 speed_cap_mps
float64 acceleration_cap_mps2
float64 yaw_rate_cap_radps
float64 yaw_acceleration_cap_radps2
