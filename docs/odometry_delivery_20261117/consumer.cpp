// Standalone measurement of callback delivery. No motion/control topics.
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <string>
#include <thread>
#include <vector>

int main(int argc, char ** argv)
{
  if (argc != 6) return 2;
  const std::string label = argv[1], mode = argv[2], reliability = argv[3], output = argv[5];
  const double hz = std::stod(argv[4]);
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(label);
  struct Row {double receipt, age, sequence;};
  std::vector<Row> rows;
  auto qos = rclcpp::QoS(reliability == "recorder" ? 10 : 1);
  if (reliability == "best_effort") qos.best_effort();
  auto sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "/delivery_probe/odometry", qos,
    [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      const double now = node->now().seconds();
      rows.push_back({now, now - rclcpp::Time(msg->header.stamp).seconds(), msg->pose.pose.position.x});
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  if (mode != "recreate") executor.add_node(node);
  if (mode == "continuous") executor.spin();
  else {
    rclcpp::WallRate rate(hz);
    while (rclcpp::ok()) {
      if (mode == "recreate") rclcpp::spin_some(node);
      else executor.spin_some();
      rate.sleep();
    }
  }
  std::ofstream file(output);
  file << "receipt,age,sequence\n" << std::setprecision(17);
  for (const auto & row : rows) file << row.receipt << ',' << row.age << ',' << row.sequence << '\n';
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
