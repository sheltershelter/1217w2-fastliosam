#include "serial_unpack/inclinometer_serial_manager.h"

int main(int argc, char *argv[])
{  
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("serial_unpack");

    bool inclinometer_success = false;
    Inclinometer::InclinometerSerialManager inclinometer_unpack(node, inclinometer_success);
    if (inclinometer_success == false)
    {
        RCLCPP_ERROR(node->get_logger(), "serial unpack failed ...");
        rclcpp::shutdown();
        return -1;
    }
    inclinometer_unpack.run();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;  
}
