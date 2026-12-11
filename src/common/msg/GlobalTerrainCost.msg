# Published global occupancy grid before planner expansion.
nav_msgs/OccupancyGrid baseline

# Row-major map aligned with baseline. -1 uses the normal planner expansion
# result. Values 0–100 replace that result before obstacle-distance checks.
int8[] clearance_costs
