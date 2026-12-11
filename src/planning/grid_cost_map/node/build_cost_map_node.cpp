#include "grid_cost_map/build_cost_map.h"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("grid_cost_map");

    bool success = true;
    BuildCostMap process(node, success);
    if (!success)
    {
        RCLCPP_ERROR(node->get_logger(), "[GridCostMap]: init failed");
        rclcpp::shutdown();
        return -1;
    }

    if (node->get_parameter("enable_continuous_terrain").as_bool()) {
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node);
        executor.spin();
    } else {
        rclcpp::spin(node);
    }
    rclcpp::shutdown();
    return 0;
}
