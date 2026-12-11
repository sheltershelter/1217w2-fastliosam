#pragma once
#include <memory>
#include <deque>
#include <set>
#include <unordered_map>
#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <common/msg/global_terrain_cost.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "global_planning/planners/TSHAstar.h"
#include "global_planning/planners/astar.h"
#include "global_planning/planners/rrt.h"
#include "global_planning/planners/rrtstar.h"
#include "global_planning/planners/genetic_algorithm.h"


class GlobalPlanning
{
public:
    explicit GlobalPlanning(const rclcpp::Node::SharedPtr & node);
    ~GlobalPlanning();

private:
    rclcpp::Node::SharedPtr node_;

    std::string input_map_topic_;
    std::string input_goal_topic_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
    rclcpp::Subscription<common::msg::GlobalTerrainCost>::SharedPtr sub_terrain_map_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;
    bool map_flag = false;
    bool goal_flag = false;
    void invalidate_path();
    builtin_interfaces::msg::Time task_stamp_;
    double tf_timeout_sec_;
    void set_map(const nav_msgs::msg::OccupancyGrid & msg,
                 const std::vector<int8_t> * clearance_costs = nullptr);
    void set_goal(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
    bool plan_to_goal(const geometry_msgs::msg::PoseStamped & request);

    void receive_base_map(const nav_msgs::msg::OccupancyGrid & map,
                          const std::vector<int8_t> * clearance_costs = nullptr);
    void receive_local_map(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);
    void update_live_obstacles();
    void add_obstacle_observation(const nav_msgs::msg::OccupancyGrid & map,
                                  const geometry_msgs::msg::TransformStamped & pose);
    void apply_live_obstacle_map(const std::set<std::size_t> & cells);
    bool route_intersects_obstacles(const nav_msgs::msg::Path & route,
        const std::set<std::size_t> & cells, double x, double y, double lookahead = 9.0) const;
    bool can_hold_route(const geometry_msgs::msg::TransformStamped & pose,
                        const std::set<std::size_t> & cells) const;
    void publish_replan_speed_limit(bool hold);

    bool enable_global_obstacle_replan_{false};
    double obstacle_replan_clearance_{0.65};
    double obstacle_replan_goal_stop_distance_{1.0};
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_local_map_;
    rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_local_ground_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_wheel_speed_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_local_path_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_replan_speed_limit_;
    rclcpp::TimerBase::SharedPtr live_obstacle_timer_;
    nav_msgs::msg::OccupancyGrid static_map_;
    std::vector<int8_t> static_clearance_;
    bool static_has_clearance_{false};
    std::deque<nav_msgs::msg::OccupancyGrid::ConstSharedPtr> pending_observations_;
    std::deque<std::pair<rclcpp::Time, std::set<std::size_t>>> obstacle_votes_;
    struct LiveObstacle
    {
        rclcpp::Time last_occupied{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_clear{0, 0, RCL_ROS_TIME};
        unsigned clear_frames = 0;
    };
    std::unordered_map<std::size_t, LiveObstacle> live_obstacles_;
    std::deque<grid_map::GridMap> ground_frames_;
    std::set<std::size_t> applied_obstacle_cells_;
    rclcpp::Time last_local_received_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_observation_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_overlay_update_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_obstacle_replan_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_replan_success_{0, 0, RCL_ROS_TIME};
    bool holding_previous_route_{false};
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr checked_local_map_;
    geometry_msgs::msg::TransformStamped checked_local_pose_;
    geometry_msgs::msg::TwistStamped wheel_speed_;
    nav_msgs::msg::Path checked_local_path_;
    rclcpp::Time local_path_received_{0, 0, RCL_ROS_TIME};
    geometry_msgs::msg::TransformStamped last_replan_pose_;
    geometry_msgs::msg::PoseStamped::ConstSharedPtr goal_request_;
    nav_msgs::msg::Path active_path_;
    bool obstacle_replan_pending_{false};

    std::string output_processed_map_topic_;
    std::string output_path_topic_;
    std::string output_auxiliary_info_topic_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_processed_map_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_auxiliary_;

    bool info_flag_ = false;
    bool save_flag_ = false;
    std::string save_dir_path_;
    std::string planner_name_;
    bool enable_continuous_terrain_{false};

    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;

    GlobalPlannerInterface * planner_ = nullptr;
    double res_ = 0;
    double ori_x_ = 0;
    double ori_y_ = 0;
};
