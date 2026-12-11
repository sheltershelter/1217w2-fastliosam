#include "can_unpack/chassis_can_manager.h"


namespace Chassis
{
/* ======================  Frame0x101  ====================== */

/* ======================  Frame0x111  ====================== */

/* ======================  Frame0x211  ====================== */

/* ======================  ChassisManager  ====================== */
ChassisManager::ChassisManager(const rclcpp::Node::SharedPtr & node, double loop_rate)
: node_(node), loop_rate_value_(loop_rate), last_update_time_(node_->now())
{
    can_port_name_ = node_->get_parameter("can0_port_name").as_string();

    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_XUV25B", 10, std::bind(&ChassisManager::cmdCallback, this, std::placeholders::_1));
    obs_cross_sub_ = node_->create_subscription<std_msgs::msg::UInt8MultiArray>(
        "/obs_cross_ctrl_mode", 10, std::bind(&ChassisManager::obsCrossCallback, this, std::placeholders::_1));
    brake_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/brake", 10, std::bind(&ChassisManager::brakeCallback, this, std::placeholders::_1));
    follow_enable_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/follow_enable", 10);

    circle_thread_ = std::thread(&ChassisManager::circleThread, this);
    circle_thread_.detach();
}

ChassisManager::~ChassisManager()
{
    // 停止使能
    follow_enable_msg_.data = false;
    follow_enable_pub_->publish(follow_enable_msg_);

    // 下发停车刹车
    frame0x111_.set_linear_velocity(0);
    frame0x111_.set_angular_velocity(0);
    frame0x111_.set_spin_turn(false);
    frame0x111_.set_obs_cross(false);
    frame0x111_.set_brake(true);
    can_frame frame0x111 = frame0x111_.get_frame_0x111();
    SocketCan can_send(can_port_name_);
    can_send.write(frame0x111);
}

void ChassisManager::circleThread()
{
    rclcpp::Time current_time;
    rclcpp::Duration filter_delay = rclcpp::Duration::from_seconds(0.08); // 过滤器延迟时间，can数据发送周期是20ms，这里设置为80毫秒

    uint8_t counter = 0;
    rclcpp::Rate loop_rate(loop_rate_value_);
    while (rclcpp::ok())
    {
        // 0x211 使能接收判断
        current_time = node_->now();
        if ((current_time - last_update_time_) > filter_delay)
        {
            follow_enable_msg_.data = false;
        }
        follow_enable_pub_->publish(follow_enable_msg_);

        // 0x101 心跳下发
        frame0x101_.set_counter(counter);
        can_frame frame0x101 = frame0x101_.get_frame_0x101();
        SocketCan can_send(can_port_name_);
        can_send.write(frame0x101);
        counter++;

        loop_rate.sleep();
    }
}

void ChassisManager::cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    frame0x111_.set_linear_velocity(msg->linear.x);
    frame0x111_.set_angular_velocity(msg->angular.z);
}

void ChassisManager::obsCrossCallback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg)
{
    if (msg->data.size() < 2)
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "obs_cross_ctrl_mode needs at least 2 bytes.");
        return;
    }
    frame0x111_.set_spin_turn(msg->data[0]);
    frame0x111_.set_obs_cross(msg->data[1]);
}

void ChassisManager::brakeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    frame0x111_.set_brake(msg->data);

    if (follow_enable_msg_.data == true)
    {
        can_frame frame0x111 = frame0x111_.get_frame_0x111();
        SocketCan can_send(can_port_name_);
        can_send.write(frame0x111);
    }
}

} // namespace Chassis
