#pragma once

#include <memory>
#include <vector>

#include <geometry_msgs/common.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>

#include "ros/ros.h"

namespace tf2_ros
{

class StaticTransformBroadcaster
{
public:
  StaticTransformBroadcaster()
  {
    publisher_ = rclcpp::create_publisher<tf2_msgs::msg::TFMessage>(
      ros::get_node(), "/tf_static", StaticBroadcasterQoS());
  }

  template<class AllocatorT = std::allocator<void>>
  StaticTransformBroadcaster(
    std::shared_ptr<rclcpp::Node> node,
    const rclcpp::QoS & qos = StaticBroadcasterQoS(),
    const rclcpp::PublisherOptionsWithAllocator<AllocatorT> & options = [] () {
      rclcpp::PublisherOptionsWithAllocator<AllocatorT> options;
      options.qos_overriding_options = rclcpp::QosOverridingOptions{
        rclcpp::QosPolicyKind::Depth,
        rclcpp::QosPolicyKind::History,
        rclcpp::QosPolicyKind::Reliability};
      options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      return options;
    } ())
  {
    publisher_ = rclcpp::create_publisher<tf2_msgs::msg::TFMessage>(
      node, "/tf_static", qos, options);
  }

  void sendTransform(const geometry_msgs::TransformStamped & transform)
  {
    sendTransform(std::vector<geometry_msgs::TransformStamped>{transform});
  }

  void sendTransform(const std::vector<geometry_msgs::TransformStamped> & transforms)
  {
    tf2_msgs::msg::TFMessage msg;
    msg.transforms = transforms;
    publisher_->publish(msg);
  }

private:
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr publisher_;
};

}  // namespace tf2_ros
