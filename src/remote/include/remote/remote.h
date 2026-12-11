#pragma once

#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "remote/message.h"
#include "remote/tcp.h"


class Remote
{
public:
    Remote() = delete;
    explicit Remote(const rclcpp::Node::SharedPtr & node);
    Remote(const Remote &) = delete;
    Remote(Remote &&) = delete;
    Remote & operator=(const Remote &) = delete;
    Remote & operator=(Remote &&) = delete;
    ~Remote() = default;

    void run();

private:
    void InitRos();

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<nav_msgs::OccupancyGrid>::SharedPtr map_sub_;
    nav_msgs::OccupancyGrid::ConstSharedPtr map_;
    void MapCallback(const nav_msgs::OccupancyGrid::ConstSharedPtr msg);

    rclcpp::Subscription<nav_msgs::Path>::SharedPtr path_sub_;
    nav_msgs::Path::ConstSharedPtr path_;
    void PathCallback(const nav_msgs::Path::ConstSharedPtr msg);

    tf2_ros::Buffer buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;

    rclcpp::Subscription<sensor_msgs::NavSatFix>::SharedPtr pos_ll_sub_;
    sensor_msgs::NavSatFix pos_ll_;
    void PositionLLCallback(const sensor_msgs::NavSatFix::ConstSharedPtr msg);

    rclcpp::Publisher<geometry_msgs::PoseStamped>::SharedPtr goal_pub_;

    TcpServer tcp_server_;
    uint16_t tcp_port_;
    std::string map_topic_;
    std::string path_topic_;
    std::string gnss_topic_;
    std::string goal_topic_;
    MessageManager msg_manager_;
    Command command_;
};
