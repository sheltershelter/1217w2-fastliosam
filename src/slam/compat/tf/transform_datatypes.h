#pragma once

#include <geometry_msgs/common.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace tf
{
using Quaternion = tf2::Quaternion;
using Vector3 = tf2::Vector3;
using Matrix3x3 = tf2::Matrix3x3;

inline geometry_msgs::Quaternion createQuaternionMsgFromRollPitchYaw(
  const double roll, const double pitch, const double yaw)
{
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  return tf2::toMsg(q);
}

inline void quaternionMsgToTF(const geometry_msgs::Quaternion & msg, tf2::Quaternion & q)
{
  q.setX(msg.x);
  q.setY(msg.y);
  q.setZ(msg.z);
  q.setW(msg.w);
}
}  // namespace tf
