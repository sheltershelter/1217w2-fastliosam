#include "can_unpack/can0_unpack.h"
#include "can_unpack/can1_unpack.h"


int main(int argc, char *argv[])
{  
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("can_unpack");
    node->declare_parameter<std::string>("can0_port_name", "can0");
    node->declare_parameter<std::string>("can1_port_name", "can1");

    Can0Unpack can0_unpack(node);
    can0_unpack.run();

    Can1Unpack can1_unpack(node);
    can1_unpack.run();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;  
}
