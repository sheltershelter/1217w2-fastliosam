#pragma once

#include <thread>
#include <iostream>
#include <cstring>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include "can_unpack/socket_can.h"


namespace Chassis
{

/* ======================  Frame0x101  ====================== */
class Frame0x101
{
public:
    Frame0x101() : frame{0}, data{0} { frame.can_id = 0x101; frame.can_dlc = 1; }
    ~Frame0x101() = default;

    /// @brief 心跳下发，0～255循环发送
    void set_counter(uint8_t counter) { data.counter = counter; }

    void clear() { data = {0}; }

    can_frame get_frame_0x101() { memcpy(frame.data, &data, 8); return frame; }

private:
    struct _Frame0x101
    {
        uint64_t counter:8;
    };

    _Frame0x101 data;
    can_frame frame;
};

/* ======================  Frame0x111  ====================== */
class Frame0x111
{
public:
    Frame0x111() : frame{0}, data{0}
    {
        frame.can_id = 0x111;
        frame.can_dlc = 8;
        set_linear_velocity(0);
        set_angular_velocity(0);
        set_spin_turn(false);
        set_obs_cross(false);
        set_brake(true);
    }
    ~Frame0x111() = default;

    /// @brief 单位：m/s -32.768～32.767 m/s
    void set_linear_velocity(double linear_velocity)
    {
        uint16_t vx = linear_velocity * 1000 + 32768;
        data.linear_high = vx >> 8;
        data.linear_low  = vx & 0xff;
    }

    /// @brief 单位：rad/s -32.768～32.767 rad/s
    void set_angular_velocity(double angular_velocity)
    {
        uint16_t wz = angular_velocity * 1000 + 32768;
        data.angular_high = wz >> 8;
        data.angular_low  = wz & 0xff;
    }

    /// @brief 1为原地转向模式，0为原始正常模式
    void set_spin_turn(bool cmd_spin_turn) { data.cmd_spin_turn = cmd_spin_turn; }

    /// @brief 1为下发越障信号，无人车停止自主，交由底盘越障，0为自主行驶
    void set_obs_cross(bool cmd_obs_cross) { data.cmd_obs_cross = cmd_obs_cross; }

    /// @brief 1为刹车，0为运动
    void set_brake(bool cmd_brake) { data.cmd_brake = cmd_brake; }

    void clear() { data = {0}; }

    can_frame get_frame_0x111() { memcpy(frame.data, &data, 8); return frame; }

private:
    struct _Frame0x111
    {
        uint64_t linear_high:8;
        uint64_t linear_low:8;

        uint64_t angular_high:8;
        uint64_t angular_low:8;

        uint64_t cmd_spin_turn:8;

        uint64_t cmd_obs_cross:8;

        uint64_t res:8;

        uint64_t cmd_brake:8;
    };

    _Frame0x111 data;
    can_frame frame;
};

/* ======================  Frame0x211  ====================== */
class Frame0x211
{
public:
    Frame0x211() : data{0} { data.follow_enabled = 0; }
    ~Frame0x211() = default;

    /// @brief 是否允许进行uwb跟随的使能，1时进行跟随，0时取消
    bool get_follow_enabled() { return static_cast<bool>(data.follow_enabled); }

    void set_frame_0x211(can_frame & frame)
    {
        frame.can_id = 0x211;
        frame.can_dlc = 1;
        memcpy(&data, frame.data, 8);
    };

private:
    struct _Frame0x211
    {
        uint64_t follow_enabled:8;
    };

    _Frame0x211 data;
};

/* ======================  ChassisManager  ====================== */
class ChassisManager
{   
public:
    ChassisManager(const rclcpp::Node::SharedPtr & node, double loop_rate_value);
    ~ChassisManager();

    void updateByFrame0x211(can_frame & frame0x211)
    {
        last_update_time_ = node_->now();

        frame0x211_.set_frame_0x211(frame0x211);
        follow_enable_msg_.data = frame0x211_.get_follow_enabled();
    }

private:
    rclcpp::Node::SharedPtr node_;
    double loop_rate_value_;
    std::string can_port_name_;

    Frame0x101 frame0x101_;
    Frame0x211 frame0x211_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr follow_enable_pub_;
    std_msgs::msg::Bool follow_enable_msg_;
    rclcpp::Time last_update_time_;
    std::thread circle_thread_;
    void circleThread();

    Frame0x111 frame0x111_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr obs_cross_sub_;
    void obsCrossCallback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg);
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr brake_sub_;
    void brakeCallback(const std_msgs::msg::Bool::SharedPtr msg);
};


}   // namespace Chassis
