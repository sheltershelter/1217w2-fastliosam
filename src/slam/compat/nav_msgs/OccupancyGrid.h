#pragma once

#include <nav_msgs/msg/occupancy_grid.hpp>

namespace nav_msgs
{
using OccupancyGrid = msg::OccupancyGrid;
using OccupancyGridConstPtr = msg::OccupancyGrid::ConstSharedPtr;
using OccupancyGridPtr = msg::OccupancyGrid::SharedPtr;
}  // namespace nav_msgs
