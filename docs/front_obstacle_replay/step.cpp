// Drive unmodified planner and controller cycles at explicit simulated times.
#include "lattice_planner/lattice_planner.h"
#include <functional>

#include <chrono>
#include <iomanip>
#include <iostream>
#include <rcl/time.h>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <thread>

using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;
using Odom = nav_msgs::msg::Odometry;
using Grid = nav_msgs::msg::OccupancyGrid;
using String = std_msgs::msg::String;

void planCycle(Lattice & lattice, rclcpp::executors::SingleThreadedExecutor & executor)
{
  lattice.BeginCycle();
  executor.spin_some();
  lattice.CallbacksFinished();
  // Same ordering as the production main_lattice.cpp.
  if (lattice.LatticeFlag() && lattice.GetLocalPath()) {
    if (lattice.WhetherReplan()) {
      lattice.LocalPathOffset();
      lattice.PubLocalPathCluster();
      lattice.GenTrajectory();
    }
    if (lattice.LatticeFlag()) {
      lattice.GenPathMsg();
      lattice.PubPdtPath();
      lattice.PubPdtPath_Veh();
      lattice.PubPathLocal_Veh();
      lattice.PubOffsetRefPath_Veh();
      lattice.PublishInputTiming();
      return;
    }
  }
  lattice.InvalidateTrajectory();
  lattice.PublishInputTiming();
}

std::function<void()> makeControlCycle(
    const rclcpp::Node::SharedPtr & node, rclcpp::executors::SingleThreadedExecutor & executor);

void printPath(const Path & path)
{
  std::cout << '[';
  const char * separator = "";
  for (const auto & pose : path.poses) {
    std::cout << separator << '[' << pose.pose.position.x << ',' << pose.pose.position.y << ']';
    separator = ",";
  }
  std::cout << ']';
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto options = rclcpp::NodeOptions();
  auto planner_node = std::make_shared<rclcpp::Node>("local_planning", options);
  auto tracker_node = std::make_shared<rclcpp::Node>("path_follow", options);
  auto io_node = std::make_shared<rclcpp::Node>("offline_step", options);
  Lattice lattice(planner_node);
  rclcpp::executors::SingleThreadedExecutor planner_executor, tracker_executor, io_executor;
  planner_executor.add_node(planner_node);
  tracker_executor.add_node(tracker_node);
  io_executor.add_node(io_node);
  const auto controlCycle = makeControlCycle(tracker_node, tracker_executor);

  auto route_pub = io_node->create_publisher<Path>("/global_planning/path", rclcpp::QoS(1).transient_local());
  auto goal_pub = io_node->create_publisher<Pose>("/move_base_simple/goal", 10);
  auto pose_pub = io_node->create_publisher<Pose>("/ndt_out/ndt_pose", 10);
  auto odom_pub = io_node->create_publisher<Odom>("/odom_by_imu_gnss", 10);
  auto map_pub = io_node->create_publisher<Grid>("/grid_cost_map/local_occupancy_grid_map", 1);
  auto ground_pub = io_node->create_publisher<grid_map_msgs::msg::GridMap>("/grid_cost_map/local_grid_map", 4);
  auto wheel_pub = io_node->create_publisher<geometry_msgs::msg::TwistStamped>("/chassis/measured_twist", 1);
  tf2_ros::TransformBroadcaster tf(io_node);

  Path local, offset, center;
  geometry_msgs::msg::Twist command;
  bool brake = true, got_command = false, got_brake = false;
  bool got_local = false, got_offset = false, got_center = false;
  auto command_sub = io_node->create_subscription<geometry_msgs::msg::Twist>("/offline/command", 10,
    [&](const geometry_msgs::msg::Twist & msg) { command = msg; got_command = true; });
  auto brake_sub = io_node->create_subscription<std_msgs::msg::Bool>("/offline/brake", 10,
    [&](const std_msgs::msg::Bool & msg) { brake = msg.data; got_brake = true; });
  std::string metrics, timing, control_timing;
  auto local_sub = io_node->create_subscription<Path>("/local_planning/pdt_path_in_map", 10,
    [&](const Path & msg) { local = msg; got_local = true; });
  auto offset_sub = io_node->create_subscription<Path>("offset_path_in_veh", 10,
    [&](const Path & msg) { offset = msg; got_offset = true; });
  auto center_sub = io_node->create_subscription<Path>("local_path_in_veh", 10,
    [&](const Path & msg) { center = msg; got_center = true; });
  common::msg::SpeedLimitedPath speed_path;
  bool got_speed_path = false;
  auto speed_path_sub = io_node->create_subscription<common::msg::SpeedLimitedPath>(
    "/local_planning/speed_limited_path", 1, [&](const common::msg::SpeedLimitedPath & msg) {
      speed_path = msg;
      got_speed_path = true;
    });
  const bool terrain_enabled = planner_node->get_parameter("enable_terrain_trajectory").as_bool();
  const bool auto_resume = planner_node->get_parameter("enable_front_obstacle_auto_resume").as_bool();
  auto metrics_sub = io_node->create_subscription<String>("/tracking/metrics", rclcpp::QoS(5).best_effort(),
    [&](const String & msg) { metrics = msg.data; });
  auto timing_sub = io_node->create_subscription<String>("/local_planning/input_timing", rclcpp::QoS(5).best_effort(),
    [&](const String & msg) { timing = msg.data; });

  auto control_timing_sub = io_node->create_subscription<String>("/tracking/input_timing",
    rclcpp::QoS(5).best_effort(), [&](const String & msg) { control_timing = msg.data; });

  const auto planner_clock = planner_node->get_clock();
  const auto tracker_clock = tracker_node->get_clock();
  if (rcl_enable_ros_time_override(planner_clock->get_clock_handle()) != RCL_RET_OK ||
      rcl_enable_ros_time_override(tracker_clock->get_clock_handle()) != RCL_RET_OK) return 2;

  // Discover all DDS endpoints before sending the one-shot route and goal.
  const auto tf_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (io_node->count_subscribers("/tf") < 2 ||
         !route_pub->get_subscription_count() || !goal_pub->get_subscription_count() ||
         odom_pub->get_subscription_count() < 2 ||
         !map_pub->get_subscription_count() || !pose_pub->get_subscription_count() ||
         (terrain_enabled && !speed_path_sub->get_publisher_count()) ||
         (auto_resume && !ground_pub->get_subscription_count()) ||
         !metrics_sub->get_publisher_count() || !control_timing_sub->get_publisher_count() ||
         !timing_sub->get_publisher_count() || !local_sub->get_publisher_count() ||
         !command_sub->get_publisher_count() || !brake_sub->get_publisher_count() ||
         !offset_sub->get_publisher_count() || !center_sub->get_publisher_count()) {
    if (std::chrono::steady_clock::now() >= tf_deadline) return 3;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  std::cout << std::setprecision(10);
  std::string operation;
  while (std::cin >> operation) {
    if (operation == "route") {
      std::int64_t stamp;
      Pose goal;
      Path route;
      std::size_t size;
      std::cin >> stamp >> goal.pose.position.x >> goal.pose.position.y >> size;
      goal.header.frame_id = "map";
      goal.header.stamp = rclcpp::Time(stamp);
      goal.pose.orientation.w = 1;
      route.header = goal.header;
      route.poses.resize(size);
      for (auto & p : route.poses) {
        std::cin >> p.pose.position.x >> p.pose.position.y >> p.pose.position.z;
        p.pose.orientation.w = 1;
      }
      goal_pub->publish(goal);
      route_pub->publish(route);
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
      // Accept the goal before the first local path reaches the tracker.
      tracker_executor.spin_some();
      planner_executor.spin_some();
      std::cout << "@ {}" << std::endl;
    } else if (operation == "step" || operation == "drop_map" || operation == "step_ground") {
      std::int64_t stamp;
      double x, y, yaw, v, w;
      bool plan, ground_observed = false;
      std::cin >> stamp >> x >> y >> yaw >> v >> w >> plan;
      if (operation == "step_ground") std::cin >> ground_observed;
      const bool publish_grid = plan && operation != "drop_map";
      if (rcl_set_ros_time_override(planner_clock->get_clock_handle(), stamp) != RCL_RET_OK ||
          rcl_set_ros_time_override(tracker_clock->get_clock_handle(), stamp) != RCL_RET_OK) return 4;
      Pose pose;
      pose.header.frame_id = "map";
      pose.header.stamp = rclcpp::Time(stamp);
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.orientation.z = std::sin(yaw * 0.5);
      pose.pose.orientation.w = std::cos(yaw * 0.5);
      geometry_msgs::msg::TransformStamped transform;
      transform.header = pose.header;
      transform.child_frame_id = "veh";
      transform.transform.translation.x = x;
      transform.transform.translation.y = y;
      transform.transform.rotation = pose.pose.orientation;
      Grid grid;
      if (publish_grid) {
        std::string hex;
        std::cin >> grid.info.resolution >> grid.info.width >> grid.info.height >>
          grid.info.origin.position.x >> grid.info.origin.position.y >> hex;
        if (hex.size() != 2 * grid.info.width * grid.info.height) return 5;
        grid.header.stamp = pose.header.stamp;
        grid.header.frame_id = "veh";
        grid.info.origin.orientation.w = 1;
        grid.data.reserve(hex.size() / 2);
        const auto nibble = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
        for (std::size_t i = 0; i < hex.size(); i += 2) {
          const auto value = nibble(hex[i]) * 16 + nibble(hex[i + 1]);
          grid.data.push_back(value == 255 ? -1 : value);
        }
      }
      tf.sendTransform(transform);
      // TF's dedicated listener threads receive over DDS.
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
      Odom odom;
      odom.header = pose.header;
      odom.child_frame_id = "veh";
      odom.pose.pose = pose.pose;
      odom.twist.twist.linear.x = v;
      odom.twist.twist.angular.z = w;
      pose_pub->publish(pose);
      odom_pub->publish(odom);
      if (wheel_pub->get_subscription_count()) {
        geometry_msgs::msg::TwistStamped wheels;
        wheels.header.stamp = pose.header.stamp;
        wheels.header.frame_id = "base_link";
        wheels.twist = odom.twist.twist;
        wheel_pub->publish(wheels);
      }
      if (publish_grid) {
        map_pub->publish(grid);
        if (operation == "step_ground") {
          grid_map::GridMap ground({"elevation_low"});
          const double width = grid.info.width * grid.info.resolution;
          const double height = grid.info.height * grid.info.resolution;
          ground.setFrameId("veh");
          ground.setTimestamp(stamp);
          ground.setGeometry(grid_map::Length(width, height), grid.info.resolution,
            grid_map::Position(grid.info.origin.position.x + 0.5 * width,
                               grid.info.origin.position.y + 0.5 * height));
          if (ground_observed) ground["elevation_low"].setConstant(-0.1225);
          ground_pub->publish(*grid_map::GridMapRosConverter::toMessage(ground));
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
      if (plan) {
        // Drain startup publications before observing this cycle.
        io_executor.spin_some();
        got_local = got_offset = got_center = got_speed_path = false;
        local.poses.clear();
        offset.poses.clear();
        center.poses.clear();
        timing.clear();
        planCycle(lattice, planner_executor);
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
      }
      metrics.clear();
      control_timing.clear();
      got_command = got_brake = false;
      controlCycle();
      const auto received_by = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
      const auto received = [&]() {
        return !metrics.empty() && !control_timing.empty() && got_command && got_brake &&
               (!plan || (!timing.empty() && got_local && got_offset && got_center &&
                 (!terrain_enabled || got_speed_path)));
      };
      do {
        io_executor.spin_some();
        if (received()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      } while (std::chrono::steady_clock::now() < received_by);
      if (!received()) return 6;
      std::cout << "@ {\"control\":" << metrics << ",\"control_timing\":" << control_timing
                << ",\"actuation\":{\"brake\":" << (brake ? "true" : "false")
                << ",\"v\":" << command.linear.x << ",\"w\":" << command.angular.z << '}';
      if (plan && got_speed_path) {
        std::cout << ",\"speed_limited_path\":{\"map_stamp_ns\":" << rclcpp::Time(speed_path.map_stamp).nanoseconds()
                  << ",\"goal_stamp_ns\":" << rclcpp::Time(speed_path.path.header.stamp).nanoseconds()
                  << ",\"points\":" << speed_path.path.poses.size()
                  << ",\"target_mps\":" << speed_path.target_speed_mps << '}';
      }
      if (plan) {
        std::cout << ",\"planning_timing\":" << timing << ",\"path\":";
        printPath(local);
        std::cout << ",\"offset\":";
        printPath(offset);
        std::cout << ",\"center\":";
        printPath(center);
      }
      std::cout << '}' << std::endl;
    } else {
      return 7;
    }
    if (!std::cin) return 8;
  }
  rclcpp::shutdown();
}
