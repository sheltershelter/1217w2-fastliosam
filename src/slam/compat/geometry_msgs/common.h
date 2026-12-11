#pragma once

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>

namespace geometry_msgs
{
using Point = msg::Point;
using PointStamped = msg::PointStamped;
using Pose = msg::Pose;
using PoseArray = msg::PoseArray;
using PoseStamped = msg::PoseStamped;
using PoseWithCovariance = msg::PoseWithCovariance;
using PoseWithCovarianceStamped = msg::PoseWithCovarianceStamped;
using Quaternion = msg::Quaternion;
using Transform = msg::Transform;
using TransformStamped = msg::TransformStamped;
using Twist = msg::Twist;
using TwistStamped = msg::TwistStamped;
using Vector3 = msg::Vector3;
}  // namespace geometry_msgs
