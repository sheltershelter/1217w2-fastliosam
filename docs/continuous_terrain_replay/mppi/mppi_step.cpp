#include "terrain_footprint.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <thread>
#include <nav2_mppi_controller/controller.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

using namespace std::chrono_literals;

double brakingLimit(const nav2_costmap_2d::Costmap2D & map,
                    const terrain_mppi::RectangularFootprint & footprint,
                    double measured, double requested, double yaw_rate)
{
  constexpr double deceleration = 0.4;
  constexpr double response = 0.25;
  constexpr double cruise = 2.0;
  const double speed = std::max(measured, requested);
  const double curvature = speed > 0.1 ? yaw_rate / speed : 0.0;
  const double margin = 0.5 * map.getResolution() + speed * response;
  const double distance = margin + speed * speed / (2.0 * deceleration);
  const int steps = std::max(1, static_cast<int>(std::ceil(distance / 0.1)));
  double cap = cruise;
  for (int i = 0; i <= steps; ++i) {
    const double station = distance * i / steps;
    const double angle = curvature * station;
    const double x = std::abs(curvature) > 1e-5 ? std::sin(angle) / curvature : station;
    const double y = std::abs(curvature) > 1e-5 ? (1.0 - std::cos(angle)) / curvature : 0.0;
    const auto risk = footprint.evaluate(map, x, y, angle);
    const double soft_cap = cruise * (1.0 - 0.85 * risk.soft / 252.0);
    const double limit = risk.hard ? 0.0 : (risk.unknown ? std::min(0.30, soft_cap) : soft_cap);
    cap = std::min(cap, std::sqrt(limit * limit + 2.0 * deceleration * std::max(0.0, station - margin)));
  }
  return cap;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("terrain_mppi_bench");
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(rclcpp::NodeOptions());
  if (costmap_ros->configure().label() != "inactive") return 2;
  auto input = rclcpp::Node::make_shared("terrain_mppi_input");
  const auto pub = input->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/grid_cost_map/local_occupancy_grid_map", rclcpp::SensorDataQoS().keep_last(1));
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!pub->get_subscription_count()) {
    if (std::chrono::steady_clock::now() > deadline) return 3;
    std::this_thread::sleep_for(10ms);
  }
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  nav2_mppi_controller::MPPIController controller;
  controller.configure(node, "FollowPath", tf, costmap_ros);
  controller.activate();
  terrain_mppi::RectangularFootprint footprint;
  footprint.configure(costmap_ros->getRobotFootprint());
  auto & map = *costmap_ros->getCostmap();
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "veh";
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist measured;
  std::cout << std::setprecision(9);
  double px, py, yaw, v, w;
  std::string hex;
  while (std::cin >> px >> py >> yaw >> v >> w >> hex) {
    if (hex.size() != 20000) return 4;
    const auto now = node->now();
    pose.header.stamp = now;
    measured.linear.x = v;
    measured.angular.z = w;
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = pose.header;
    grid.info.width = grid.info.height = 100;
    grid.info.resolution = 0.30f;
    grid.info.origin.position.x = grid.info.origin.position.y = -15.0;
    grid.info.origin.orientation.w = 1.0;
    grid.data.reserve(hex.size() / 2);
    const auto nibble = [](char c) {return c <= '9' ? c - '0' : c - 'a' + 10;};
    for (std::size_t i = 0; i < hex.size(); i += 2) {
      const auto value = nibble(hex[i]) * 16 + nibble(hex[i + 1]);
      grid.data.push_back(value == 255 ? -1 : value);
    }
    pub->publish(grid);
    std::this_thread::sleep_for(4ms);
    costmap_ros->getLayeredCostmap()->updateMap(0.0, 0.0, 0.0);

    nav_msgs::msg::Path plan;
    plan.header = pose.header;
    for (int i = 0; i <= 110; ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header = plan.header;
      const double dx = -1.0 + 0.20 * i - px;
      const double dy = -py;
      p.pose.position.x = dx * std::cos(yaw) + dy * std::sin(yaw);
      p.pose.position.y = -dx * std::sin(yaw) + dy * std::cos(yaw);
      p.pose.orientation.z = std::sin(-0.5 * yaw);
      p.pose.orientation.w = std::cos(-0.5 * yaw);
      plan.poses.push_back(p);
    }
    controller.setPlan(plan);
    double raw_v = 0.0, raw_w = 0.0;
    double command_v = 0.0, command_w = 0.0;
    bool valid = false;
    const auto started = std::chrono::steady_clock::now();
    try {
      if (costmap_ros->getLayeredCostmap()->isCurrent()) {
        const auto control = controller.computeVelocityCommands(pose, measured, nullptr);
        if (std::isfinite(control.twist.linear.x + control.twist.angular.z)) {
          raw_v = control.twist.linear.x;
          raw_w = control.twist.angular.z;
          command_v = std::clamp(raw_v, 0.0, brakingLimit(map, footprint, v, raw_v, raw_w));
          command_w = command_v > 0.0 ? raw_w : 0.0;
          valid = true;
        }
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(node->get_logger(), "MPPI step stopped: %s", e.what());
    }
    const double milliseconds = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    std::cout << "@ {\"v\":" << command_v << ",\"w\":" << command_w
      << ",\"raw_v\":" << raw_v << ",\"raw_w\":" << raw_w << ",\"controller_ms\":" << milliseconds
      << ",\"valid\":" << (valid ? "true" : "false") << ",\"first_cells\":[";
    for (unsigned int i = 0; i < 6; ++i) {
      if (i) std::cout << ',';
      std::cout << static_cast<int>(map.getCost(i, 0));
    }
    std::cout << "]}" << std::endl;
  }
  controller.deactivate();
  controller.cleanup();
  costmap_ros->cleanup();
  rclcpp::shutdown();
  return 0;
}
