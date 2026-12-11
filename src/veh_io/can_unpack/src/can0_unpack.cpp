#include "can_unpack/can0_unpack.h"


Can0Unpack::Can0Unpack(const rclcpp::Node::SharedPtr & node)
: node_(node), can_port_name_(node_->get_parameter("can0_port_name").as_string()), chassis_manager_(node, 20)
{
}

Can0Unpack::~Can0Unpack()
{
}

void Can0Unpack::run()
{
    receive_thread_ = std::thread(&Can0Unpack::receiveThread, this);
    receive_thread_.detach();
}

void Can0Unpack::receiveThread() 
{
    RCLCPP_INFO(node_->get_logger(), "%s: receiveThread: waiting for can frame...", can_port_name_.c_str());
    SocketCan can_read(can_port_name_);
    can_frame frame{};  

    // 循环接收数据
    while (rclcpp::ok())
    {
        if (can_read.read(frame) < 0)
        {
            //表示没有读到数据
            if (errno == EWOULDBLOCK)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            else
                RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "%s fail to receive frame!", can_port_name_.c_str());
        }
        else
        {
            // frame.can_id &= CAN_EFF_MASK;
            // 解包特定can数据帧
            switch (frame.can_id)
            {
            case 0x211:
                chassis_manager_.updateByFrame0x211(frame);
                break;
            default:
                break;
            }
        }
    }
}
