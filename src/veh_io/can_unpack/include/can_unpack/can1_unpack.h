#pragma once

#include <iostream>
#include <string>  
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "can_unpack/socket_can.h"
#include "can_unpack/imu_gnss_can_manager.h"

class Can1Unpack
{
public:
    explicit Can1Unpack(const rclcpp::Node::SharedPtr & node);
    ~Can1Unpack();

    void run();

private:
    rclcpp::Node::SharedPtr node_;
    std::string can_port_name_;

    // imu_gnss
    ImuGnss::ImuGnssManager imu_gnss_manager_;

    // 多线程数据处理
    std::thread receive_thread_;
    void receiveThread();
};
