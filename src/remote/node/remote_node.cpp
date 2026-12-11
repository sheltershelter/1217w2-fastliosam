#include "remote/remote.h"

#include <memory>

#include <rclcpp/rclcpp.hpp>


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("remote_node");

    Remote remote(node);
    remote.run();

    rclcpp::shutdown();
    return 0;
}
