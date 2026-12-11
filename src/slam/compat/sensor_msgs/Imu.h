#pragma once

#include <sensor_msgs/msg/imu.hpp>

#include "geometry_msgs/common.h"

namespace sensor_msgs
{
using Imu = msg::Imu;
using ImuConstPtr = msg::Imu::ConstSharedPtr;
using ImuPtr = msg::Imu::SharedPtr;
}  // namespace sensor_msgs
