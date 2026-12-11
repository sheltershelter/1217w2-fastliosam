#include "remote/remote.h"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <thread>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


Remote::Remote(const rclcpp::Node::SharedPtr & node)
: node_(node),
  buffer_(node_->get_clock()),
  listener_(std::make_shared<tf2_ros::TransformListener>(buffer_, node_))
{
    InitRos();
}

void Remote::run()
{
    while (tcp_server_.SetListen(tcp_port_, 1) == -1)
    {
        RCLCPP_WARN(node_->get_logger(), "[Remote]: Server failed to listen port :%u. Retrying...", tcp_port_);
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    while (rclcpp::ok())
    {
        RCLCPP_INFO(node_->get_logger(), "[Remote]: Waiting for remote connection...");
        TcpSocket sock = tcp_server_.Accept();
        RCLCPP_INFO(node_->get_logger(), "[Remote]: Connect to remoter successfully!");
        RCLCPP_INFO(
            node_->get_logger(), "[Remote]: Remote IP: %s, Port: %u.",
            sock.GetClientIP().c_str(), sock.GetClientPort());

        while (rclcpp::ok())
        {
            static constexpr const uint8_t header_length = msg_manager_.GetHeaderLength();
            static constexpr const uint8_t command_length = msg_manager_.GetCommandLength();
            static constexpr const uint8_t sub_command_length = msg_manager_.GetSubCommandLength();
            static constexpr const uint8_t success_flag_length = msg_manager_.GetSuccessFlagLength();
            static constexpr const uint8_t tail_length = msg_manager_.GetTailLength();
            static constexpr const uint8_t data_goal_xy_length = msg_manager_.GetDataGoalXYLength();
            static constexpr const uint8_t data_goal_ll_length = msg_manager_.GetDataGoalLLLength();
            std::vector<uint8_t> feedback(header_length + command_length + sub_command_length + success_flag_length + tail_length);
            feedback.clear();

            std::vector<uint8_t> header(header_length);
            if (!sock.RecvN(header, header_length))
            {
                break;
            }
            if (!msg_manager_.CheckHeader(header))
            {
                RCLCPP_WARN(node_->get_logger(), "[Remote]: Invalid header.");
                continue;
            }
            msg_manager_.SetHeader(feedback);

            std::vector<uint8_t> command(command_length);
            if (!sock.RecvN(command, command_length))
            {
                break;
            }
            Command::Type cmd_type = msg_manager_.GetCommand(command);
            msg_manager_.SetCommand(feedback, cmd_type);

            if (cmd_type == Command::Type::FOLLOW_OPERATION)
            {
                std::vector<uint8_t> follow_command(sub_command_length);
                if (!sock.RecvN(follow_command, sub_command_length))
                {
                    break;
                }
                Command::FollowType follow_type = msg_manager_.GetFollowType(follow_command);
                msg_manager_.SetFollowType(feedback, follow_type);
            }
            else if (cmd_type == Command::Type::SLAM_OPERATION)
            {
                std::vector<uint8_t> slam_command(sub_command_length);
                if (!sock.RecvN(slam_command, sub_command_length))
                {
                    break;
                }
                Command::SlamType slam_type = msg_manager_.GetSlamType(slam_command);
                msg_manager_.SetSlamType(feedback, slam_type);
            }
            else if (cmd_type == Command::Type::AUTO_OPERATION)
            {
                std::vector<uint8_t> auto_command(sub_command_length);
                if (!sock.RecvN(auto_command, sub_command_length))
                {
                    break;
                }
                Command::AutoType auto_type = msg_manager_.GetAutoType(auto_command);
                msg_manager_.SetAutoType(feedback, auto_type);

                if (auto_type == Command::AutoType::MAP)
                {
                    rclcpp::spin_some(node_);
                    double lon_ori;
                    double lat_ori;
                    node_->get_parameter_or("longitude_map_ori", lon_ori, 0.0);
                    node_->get_parameter_or("latitude_map_ori", lat_ori, 0.0);
                    msg_manager_.SetOccupancyGridMap(feedback, *map_, lon_ori, lat_ori);
                }
                else if (auto_type == Command::AutoType::PATH)
                {
                    rclcpp::spin_some(node_);
                    msg_manager_.SetPath(feedback, *path_);
                }
                else if (auto_type == Command::AutoType::VEHICLE_POSITION_XY)
                {
                    geometry_msgs::TransformStamped pose;
                    try
                    {
                        pose = buffer_.lookupTransform(
                            "map", "veh", rclcpp::Time(0), rclcpp::Duration::from_seconds(1.0));
                    }
                    catch (const tf2::LookupException & e)
                    {
                        RCLCPP_WARN(node_->get_logger(), "%s", e.what());
                    }
                    msg_manager_.SetVehiclePositionXY(feedback, pose);
                }
                else if (auto_type == Command::AutoType::VEHICLE_POSITION_LL)
                {
                    rclcpp::spin_some(node_);
                    msg_manager_.SetVehiclePositionLL(feedback, pos_ll_);
                }
                else if (auto_type == Command::AutoType::GOAL_XY)
                {
                    std::vector<uint8_t> data_goal(data_goal_xy_length);
                    if (!sock.RecvN(data_goal, data_goal_xy_length))
                    {
                        break;
                    }
                    std::cout << "raw goal_xy data bytes: \n\t";
                    for (auto byte : data_goal)
                    {
                        std::cout << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                    }
                    std::cout << std::endl;

                    const geometry_msgs::Pose goal = msg_manager_.GetGoalXY(data_goal);
                    geometry_msgs::PoseStamped goal_stamped;
                    goal_stamped.header.frame_id = "map";
                    goal_stamped.header.stamp = node_->now();
                    goal_stamped.pose = goal;
                    goal_pub_->publish(goal_stamped);

                    std::cout << "recv goal_xy:" << std::endl;
                    std::cout << goal_stamped.pose.position.x << " " << goal_stamped.pose.position.y
                        << " " << tf2::getYaw(goal.orientation) << std::endl << std::endl;

                    msg_manager_.SetGoalLL(feedback, goal);
                }
                else if (auto_type == Command::AutoType::GOAL_LL)
                {
                    std::vector<uint8_t> data_goal(data_goal_ll_length);
                    if (!sock.RecvN(data_goal, data_goal_ll_length))
                    {
                        break;
                    }
                    std::cout << "raw goal_ll data bytes: \n\t";
                    for (auto byte : data_goal)
                    {
                        std::cout << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
                    }
                    std::cout << std::endl;

                    const geometry_msgs::Pose goal = msg_manager_.GetGoalLL(data_goal);
                    geometry_msgs::PoseStamped goal_stamped;
                    goal_stamped.header.frame_id = "map";
                    goal_stamped.header.stamp = node_->now();
                    goal_stamped.pose = goal;
                    goal_pub_->publish(goal_stamped);

                    std::cout << "recv goal_ll:" << std::endl;
                    std::cout << goal_stamped.pose.position.x << " " << goal_stamped.pose.position.y << std::endl << std::endl;

                    msg_manager_.SetGoalXY(feedback, goal);
                }
                else
                {
                    RCLCPP_WARN(node_->get_logger(), "[Remote]: Wrong command AutoType.");
                    continue;
                }
            }
            else
            {
                std::string info;
                const bool success = command_.Execute(cmd_type, info);
                msg_manager_.SetSuccessFlag(feedback, success);
                if (success == true)
                {
                    RCLCPP_INFO(node_->get_logger(), "[Remote]: %s", info.c_str());
                }
                else
                {
                    RCLCPP_WARN(node_->get_logger(), "[Remote]: %s", info.c_str());
                }
            }

            std::vector<uint8_t> tail(tail_length);
            if (!sock.RecvN(tail, tail_length))
            {
                break;
            }
            if (!msg_manager_.CheckTail(tail))
            {
                RCLCPP_WARN(node_->get_logger(), "[Remote]: Invalid tail.");
                continue;
            }
            msg_manager_.SetTail(feedback);

            if (!sock.SendN(feedback))
            {
                break;
            }

            std::cout << "raw feedback data bytes: \n\t";
            for (auto byte : feedback)
            {
                std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
            }
            std::cout << std::endl << std::endl;
        }

        if (rclcpp::ok())
        {
            RCLCPP_WARN(node_->get_logger(), "[Remote]: Connection lost with remote.");
            command_.ResetStatus();
        }
        else
        {
            RCLCPP_WARN(node_->get_logger(), "[Remote]: Connection lost with ros.");
        }
    }
}

void Remote::InitRos()
{
    tcp_port_ = static_cast<uint16_t>(node_->declare_parameter<int>("tcp_port", 5001));

    map_topic_ = node_->declare_parameter<std::string>("map_topic", "/grid_cost_map/global_occupancy_grid_map");
    path_topic_ = node_->declare_parameter<std::string>("path_topic", "/global_planning/path");
    gnss_topic_ = node_->declare_parameter<std::string>("gnss_topic", "/gnss");
    goal_topic_ = node_->declare_parameter<std::string>("goal_topic", "/move_base_simple/goal");
    node_->declare_parameter<double>("longitude_map_ori", 0.0);
    node_->declare_parameter<double>("latitude_map_ori", 0.0);

    map_sub_ = node_->create_subscription<nav_msgs::OccupancyGrid>(
        map_topic_, rclcpp::QoS(1),
        std::bind(&Remote::MapCallback, this, std::placeholders::_1));
    path_sub_ = node_->create_subscription<nav_msgs::Path>(
        path_topic_, rclcpp::QoS(1),
        std::bind(&Remote::PathCallback, this, std::placeholders::_1));
    pos_ll_sub_ = node_->create_subscription<sensor_msgs::NavSatFix>(
        gnss_topic_, rclcpp::QoS(1),
        std::bind(&Remote::PositionLLCallback, this, std::placeholders::_1));
    goal_pub_ = node_->create_publisher<geometry_msgs::PoseStamped>(
        goal_topic_, rclcpp::QoS(1).reliable().transient_local());
}

void Remote::MapCallback(const nav_msgs::OccupancyGrid::ConstSharedPtr msg)
{
    map_ = msg;
}

void Remote::PathCallback(const nav_msgs::Path::ConstSharedPtr msg)
{
    path_ = msg;
}

void Remote::PositionLLCallback(const sensor_msgs::NavSatFix::ConstSharedPtr msg)
{
    pos_ll_ = *msg;
}
