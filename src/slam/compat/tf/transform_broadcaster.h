#pragma once

#include <memory>

#include <geometry_msgs/common.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "ros/ros.h"
#include "tf/transform_datatypes.h"

namespace tf
{

class StampedTransform
{
public:
  rclcpp::Time stamp_;
  std::string frame_id_;
  std::string child_frame_id_;

  StampedTransform() : stamp_(0, 0, RCL_SYSTEM_TIME) {}

  void setRotation(const Quaternion & q)
  {
    transform_.rotation.x = q.x();
    transform_.rotation.y = q.y();
    transform_.rotation.z = q.z();
    transform_.rotation.w = q.w();
  }

  void setOrigin(const Vector3 & v)
  {
    transform_.translation.x = v.x();
    transform_.translation.y = v.y();
    transform_.translation.z = v.z();
  }

  geometry_msgs::TransformStamped toMsg() const
  {
    geometry_msgs::TransformStamped msg;
    msg.header.stamp = stamp_;
    msg.header.frame_id = frame_id_;
    msg.child_frame_id = child_frame_id_;
    msg.transform = transform_;
    return msg;
  }

private:
  geometry_msgs::Transform transform_;
};

class TransformBroadcaster
{
public:
  TransformBroadcaster()
  : broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(ros::get_node()))
  {
  }

  void sendTransform(const StampedTransform & transform)
  {
    broadcaster_->sendTransform(transform.toMsg());
  }

private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
};

}  // namespace tf
