#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mapOptmization");
  RCLCPP_ERROR(
    node->get_logger(),
    "LeGO-LOAM mapOptmization requires GTSAM. Install GTSAM and rebuild to enable mapping.");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 1;
}
