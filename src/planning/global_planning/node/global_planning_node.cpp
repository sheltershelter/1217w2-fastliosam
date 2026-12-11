#include "global_planning/global_planning.h"
#include <rclcpp/rclcpp.hpp>


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("global_planning");

    GlobalPlanning GP(node);

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
