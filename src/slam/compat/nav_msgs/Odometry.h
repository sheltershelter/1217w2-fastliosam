#pragma once

#include <nav_msgs/msg/odometry.hpp>

#include "geometry_msgs/common.h"

namespace nav_msgs
{
using Odometry = msg::Odometry;
using OdometryConstPtr = msg::Odometry::ConstSharedPtr;
using OdometryPtr = msg::Odometry::SharedPtr;
}  // namespace nav_msgs
