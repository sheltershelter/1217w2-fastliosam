#include "can_unpack/imu_gnss_can_manager.h"


namespace ImuGnss
{
/* ======================  Frame0x182001  ====================== */

/* ======================  Frame0x182002  ====================== */

/* ======================  Frame0x182003  ====================== */

/* ======================  Frame0x182004  ====================== */

/* ======================  Frame0x182005  ====================== */

/* ======================  Frame0x182006  ====================== */

/* ======================  Frame0x182007  ====================== */

/* ======================  Frame0x182008  ====================== */

/* ======================  Frame0x182009  ====================== */

/* ======================  Frame0x18200A  ====================== */

/* ======================  Frame0x18200B  ====================== */

/* ======================  Frame0x18200C  ====================== */

/* ======================  Frame0x18200D  ====================== */

/* ======================  ImuGnssCanManager  ====================== */
ImuGnssManager::ImuGnssManager(const rclcpp::Node::SharedPtr & node) : node_(node)
{
    imu_gnss_pub_ = node_->create_publisher<can_unpack::msg::ImuGnss>("/imu_gnss", 10);
}

void ImuGnssManager::updateByFrame0x182001(can_frame & frame0x182001)
{
    imu_gnss_msg_.header.stamp = node_->now();
    imu_gnss_msg_.header.frame_id = "imu_gnss";

    frame0x182001_.clear();
    frame0x182001_.set_frame_0x182001(frame0x182001);
    imu_gnss_msg_.counter = frame0x182001_.get_counter();
    imu_gnss_msg_.rtk_time = frame0x182001_.get_rtk_time();

}

void ImuGnssManager::updateByFrame0x182002(can_frame & frame0x182002)
{
    frame0x182002_.clear();
    frame0x182002_.set_frame_0x182002(frame0x182002);
    imu_gnss_msg_.status[0] = frame0x182002_.get_gps_status();
    imu_gnss_msg_.status[1] = frame0x182002_.get_imu_status();
    imu_gnss_msg_.status[2] = frame0x182002_.get_rtk_status();
    imu_gnss_msg_.status[3] = frame0x182002_.get_fix_type();
    imu_gnss_msg_.status[4] = frame0x182002_.get_satellites_used();
    imu_gnss_msg_.status[5] = frame0x182002_.get_rtk_type();
}

void ImuGnssManager::updateByFrame0x182003(can_frame & frame0x182003)
{
    frame0x182003_.clear();
    frame0x182003_.set_frame_0x182003(frame0x182003);
    imu_gnss_msg_.year   = frame0x182003_.get_year();
    imu_gnss_msg_.month  = frame0x182003_.get_month();
    imu_gnss_msg_.day    = frame0x182003_.get_day();
    imu_gnss_msg_.hour   = frame0x182003_.get_hour();
    imu_gnss_msg_.minute = frame0x182003_.get_min();
    imu_gnss_msg_.second = frame0x182003_.get_sec();
    imu_gnss_msg_.week   = frame0x182003_.get_week();
}

void ImuGnssManager::updateByFrame0x182004(can_frame & frame0x182004)
{
    frame0x182004_.clear();
    frame0x182004_.set_frame_0x182004(frame0x182004);
    imu_gnss_msg_.latitude  = frame0x182004_.get_lat();
    imu_gnss_msg_.longitude = frame0x182004_.get_lon();
}

void ImuGnssManager::updateByFrame0x182005(can_frame & frame0x182005)
{
    frame0x182005_.clear();
    frame0x182005_.set_frame_0x182005(frame0x182005);
    imu_gnss_msg_.altitude  = frame0x182005_.get_alt();
    imu_gnss_msg_.latitude  += frame0x182005_.get_h_lat();
    imu_gnss_msg_.longitude += frame0x182005_.get_h_lon();
}

void ImuGnssManager::updateByFrame0x182006(can_frame & frame0x182006)
{
    frame0x182006_.clear();
    frame0x182006_.set_frame_0x182006(frame0x182006);
    imu_gnss_msg_.pose.position.x = frame0x182006_.get_X();
    imu_gnss_msg_.pose.position.y = frame0x182006_.get_Y();
}

void ImuGnssManager::updateByFrame0x182007(can_frame & frame0x182007)
{
    frame0x182007_.clear();
    frame0x182007_.set_frame_0x182007(frame0x182007);
    imu_gnss_msg_.hdop = frame0x182007_.get_hdop();
    imu_gnss_msg_.twist.linear.x = frame0x182007_.get_Vx();
}

void ImuGnssManager::updateByFrame0x182008(can_frame & frame0x182008)
{
    frame0x182008_.clear();
    frame0x182008_.set_frame_0x182008(frame0x182008);
    imu_gnss_msg_.twist.linear.y = frame0x182008_.get_Vy();
    imu_gnss_msg_.twist.linear.z = frame0x182008_.get_Vz();
}

void ImuGnssManager::updateByFrame0x182009(can_frame & frame0x182009)
{
    frame0x182009_.clear();
    frame0x182009_.set_frame_0x182009(frame0x182009);
    imu_gnss_msg_.head = frame0x182009_.get_head();
    imu_gnss_msg_.acceleration.linear.x = -frame0x182009_.get_ax();// 注意，加速度，北理罗总的惯导的线加速度全是负方向了，要反过来
}

void ImuGnssManager::updateByFrame0x18200A(can_frame & frame0x18200A)
{
    frame0x18200A_.clear();
    frame0x18200A_.set_frame_0x18200A(frame0x18200A);
    imu_gnss_msg_.acceleration.linear.y = frame0x18200A_.get_ay();
    imu_gnss_msg_.acceleration.linear.z = frame0x18200A_.get_az();
}

void ImuGnssManager::updateByFrame0x18200B(can_frame & frame0x18200B)
{
    frame0x18200B_.clear();
    frame0x18200B_.set_frame_0x18200B(frame0x18200B);
    imu_gnss_msg_.euler[0] = frame0x18200B_.get_thex(); //可使用，roll，rad
    imu_gnss_msg_.euler[1] = frame0x18200B_.get_they(); // 可使用，pitch，rad
    // roll  = frame0x18200B_.get_thex();
    // pitch = frame0x18200B_.get_they();
}

void ImuGnssManager::updateByFrame0x18200C(can_frame & frame0x18200C)
{
    frame0x18200C_.clear();
    frame0x18200C_.set_frame_0x18200C(frame0x18200C);
    // yaw = frame0x18200C_.get_thez(); // 北理罗总的惯导们：thez不准不建议用，使用head替换thez。
    imu_gnss_msg_.euler[2] = -(imu_gnss_msg_.head - 90) / 180 * M_PI; //yaw，需注意head是以指南针坐标系-顺时针为正，以North为0； 各种算法以东北天坐标系-逆时针为正，以East为0。
    tf2::Quaternion orientation;
    orientation.setRPY(imu_gnss_msg_.euler[0], imu_gnss_msg_.euler[1], imu_gnss_msg_.euler[2]);
    imu_gnss_msg_.pose.orientation = tf2::toMsg(orientation);
    imu_gnss_msg_.twist.angular.x = frame0x18200C_.get_wx();
}

void ImuGnssManager::pubByFrame0x18200D(can_frame & frame0x18200D)
{
    frame0x18200D_.clear();
    frame0x18200D_.set_frame_0x18200D(frame0x18200D);
    imu_gnss_msg_.twist.angular.y = frame0x18200D_.get_wy();
    imu_gnss_msg_.twist.angular.z = frame0x18200D_.get_wz();
    imu_gnss_pub_->publish(imu_gnss_msg_);
}

}   // namespace ImuGnss
