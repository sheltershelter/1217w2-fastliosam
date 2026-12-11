#pragma once

#include <deque>
#include <memory>
#include <cmath> 
#include <numeric> 

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "can_unpack/msg/imu_gnss.hpp"

// #include <Eigen/Core>
#include <yaml-cpp/yaml.h>


class ImuGNSSProcess
{
private:
    rclcpp::Node::SharedPtr node_;

    rclcpp::Subscription<can_unpack::msg::ImuGnss>::SharedPtr imu_gnss_sub_;
    void imuGNSSCallback(const can_unpack::msg::ImuGnss::SharedPtr msg);

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_gnss_pub_;
    nav_msgs::msg::Odometry odom_gnss_msg;

    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_pub_;
    sensor_msgs::msg::NavSatFix gnss_msg;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_gnss_init_pub_;
    nav_msgs::msg::Odometry odom_gnss_init_msg;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_raw_data_pub_;
    sensor_msgs::msg::Imu imu_raw_data_msg;

    // rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imuAdjustedDataPub;
    // sensor_msgs::Imu imu_adjusted_data_msg;
    // void init_imu_adjust_matrix();
    // Eigen::Matrix<double, 3, 1> biasVector;
    // Eigen::Matrix<double, 3, 3> misalignmentMatrix;
    // Eigen::Matrix<double, 3, 3> scaleMatrix;

    tf2_ros::Buffer buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    // geometry_msgs::msg::TransformStamped imu_gnss2veh_tfs;
    geometry_msgs::msg::TransformStamped veh2imu_gnss_tfs;
    double imu_gnss_dis_to_veh;
    double imu_gnss_angle_to_veh;


    size_t deque_size;
    size_t deque_filtered_size;
    // std::deque<geometry_msgs::msg::Point> point_deque;
    std::deque<geometry_msgs::msg::Twist> twist_deque;
    std::deque<double> altitude_deque;
    std::deque<float> roll_deque;
    std::deque<float> pitch_deque;
    std::deque<float> yaw_deque;
    std::deque<float> roll_filtered_deque;
    std::deque<float> pitch_filtered_deque;
    std::deque<float> yaw_filtered_deque;
    std::deque<geometry_msgs::msg::Vector3> angular_velocity_deque;
    std::deque<geometry_msgs::msg::Vector3> linear_acceleration_deque;


    bool flag_init;
    // double X_init;
    // double Y_init;
    double yaw_init;
    double longitude_init;
    double latitude_init;
    double altitude_init;

public:
    explicit ImuGNSSProcess(const rclcpp::Node::SharedPtr & node);
    ~ImuGNSSProcess();
};
