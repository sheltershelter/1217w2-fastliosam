#include "can_unpack/can1_unpack.h"


Can1Unpack::Can1Unpack(const rclcpp::Node::SharedPtr & node)
: node_(node), can_port_name_(node_->get_parameter("can1_port_name").as_string()), imu_gnss_manager_(node)
{
}

Can1Unpack::~Can1Unpack()
{
}

void Can1Unpack::run()
{
    receive_thread_ = std::thread(&Can1Unpack::receiveThread, this);
    receive_thread_.detach();
}

void Can1Unpack::receiveThread() 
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
            frame.can_id &= CAN_EFF_MASK;
            // 解包特定can数据帧
            switch (frame.can_id)
            {
            // imu_gnss
            case 0x182001:
                imu_gnss_manager_.updateByFrame0x182001(frame);
                break;
            case 0x182002:
                imu_gnss_manager_.updateByFrame0x182002(frame);
                break;
            case 0x182003:
                imu_gnss_manager_.updateByFrame0x182003(frame);
                break;
            case 0x182004:
                imu_gnss_manager_.updateByFrame0x182004(frame);
                break;
            case 0x182005:
                imu_gnss_manager_.updateByFrame0x182005(frame);
                break;
            case 0x182006:
                imu_gnss_manager_.updateByFrame0x182006(frame);
                break;
            case 0x182007:
                imu_gnss_manager_.updateByFrame0x182007(frame);
                break;
            case 0x182008:
                imu_gnss_manager_.updateByFrame0x182008(frame);
                break;
            case 0x182009:
                imu_gnss_manager_.updateByFrame0x182009(frame);
                break;
            case 0x18200A:
                imu_gnss_manager_.updateByFrame0x18200A(frame);
                break;
            case 0x18200B:
                imu_gnss_manager_.updateByFrame0x18200B(frame);
                break;
            case 0x18200C:
                imu_gnss_manager_.updateByFrame0x18200C(frame);
                break;
            case 0x18200D:
                imu_gnss_manager_.pubByFrame0x18200D(frame);
                break;
            default:
                break;
            }

        }
    }
}
