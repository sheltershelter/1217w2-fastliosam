#pragma once

#include <iostream>
#include <string>  
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "can_unpack/socket_can.h"
#include "can_unpack/chassis_can_manager.h"

class Can0Unpack
{
public:
    explicit Can0Unpack(const rclcpp::Node::SharedPtr & node);
    ~Can0Unpack();

    void run();

private:
    rclcpp::Node::SharedPtr node_;
    std::string can_port_name_;

    // chassis
    Chassis::ChassisManager chassis_manager_;

    // 多线程数据处理
    std::thread receive_thread_;
    void receiveThread();
};
