#pragma once

#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <grid_map_core/iterators/CircleIterator.hpp>
#include <filters/filter_chain.hpp>
#include <atomic>
#include <memory>
#include <mutex>
#include <chrono>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <common/msg/global_terrain_cost.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl_conversions/pcl_conversions.h>
#include "grid_cost_map/front_obstacle_layer.h"
#include "grid_cost_map/obstacle_memory.h"
#include "grid_cost_map/startup_history.h"
#include "grid_cost_map/rear_history_review.h"

using PointType = pcl::PointXYZI;

class BuildCostMap
{
public:
    BuildCostMap(const rclcpp::Node::SharedPtr & node, bool & success);
    ~BuildCostMap() = default;

private:
    using PointXY = std::pair<double, double>;

    rclcpp::Node::SharedPtr node_;
    std::string global_laser_cloud_topic_;
    std::string local_laser_cloud_topic_;
    double global_map_res_;
    double local_map_res_;
    double local_map_length_;
    double global_inflation_radius_, local_inflation_radius_;
    double local_ground_z_;
    bool enable_continuous_terrain_;
    bool enable_global_obstacle_replan_;
    double terrain_height_dead_, terrain_height_lethal_;
    double terrain_prior_tf_wait_sec_;
    bool enable_temporal_ground_prior_;
    bool enable_temporal_obstacle_review_;
    bool enable_dynamic_obstacle_memory_;
    bool gate_startup_history_{false};
    bool enable_rear_history_review_{false};
    temporal_obstacle::RearHistoryReview rear_review_;
  temporal_obstacle::StartupHistory startup_history_;
  std::map<temporal_obstacle::Cell, int64_t> startup_hard_;
  temporal_obstacle::ObstacleMemory obstacle_memory_;
    double temporal_ground_window_sec_;
    int temporal_ground_cost_;
    double temporal_ground_max_age_sec_{0.50};
    double temporal_hard_window_sec_{2.0};
    double terrain_prior_tf_max_staleness_sec_{0.25};
    bool global_prior_allow_single_return_{true};
    bool enable_local_terrain_geometry_{false};
    double terrain_step_ramp_allowance_deg_{12.0};
    int terrain_single_point_cost_{0};
    int terrain_single_point_min_neighbors_{3};
    bool temporal_ground_kalman_fusion_{false};
    double temporal_ground_std_dead_m_{0.025};
    double terrain_global_gap_radius_, terrain_global_gap_floor_span_;
    int terrain_global_gap_cost_;
    int global_lethal_min_component_cells_{0};
    int global_lethal_min_elevated_points_{0};
    std::vector<double> global_clearance_bounds_;
    bool global_clearance_auto_;
    double global_overhead_clearance_;
    double global_ground_obstacle_height_;
    grid_map::GridMap global_map_, local_map_;
    filters::FilterChain<grid_map::GridMap> global_filters_, local_filters_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub_global_layers_, pub_local_layers_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subGlobalLaserCloud_;
    void GlobalLaserCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subLocalLaserCloud_;
    void LocalLaserCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
    void DrainLocalScans();
    using CloudMessage = sensor_msgs::msg::PointCloud2;
    using CloudQueue = std::deque<CloudMessage::ConstSharedPtr>;
    void ProcessLocalScan(const CloudMessage & msg, const tf2::Transform * to_global,
                          const CloudMessage * ground = nullptr, const CloudMessage * non_ground = nullptr,
                          bool exact_pose = false);
    void UpdateTemporalGround(const rclcpp::Time & stamp, const tf2::Transform * pose,
                              const CloudMessage * ground, const CloudMessage * non_ground,
                              std::vector<grid_map::Index> & front_obstacles, bool exact_pose);
    static CloudMessage::ConstSharedPtr ScanAt(const CloudQueue & queue, const rclcpp::Time & stamp);
    rclcpp::CallbackGroup::SharedPtr scan_input_group_;
    std::mutex scan_queue_mutex_;
    CloudQueue temporal_ground_scans_, temporal_non_ground_scans_;
    rclcpp::Subscription<CloudMessage>::SharedPtr temporal_ground_sub_, temporal_non_ground_sub_;
    struct TemporalEvidence {
        int64_t first_ground = 0;
        int64_t last_ground = 0;
        double mean_z = 0.0;
        double var_z = 0.0;
        int ground_obs_count = 0;
    };
    std::map<std::pair<int, int>, TemporalEvidence> temporal_cells_;
    int64_t last_temporal_scan_ = 0;
    int64_t last_temporal_clock_ = 0;
    tf2::Transform last_temporal_pose_;
    struct PendingLocalScan {
        sensor_msgs::msg::PointCloud2::ConstSharedPtr message;
        std::chrono::steady_clock::time_point queued_at;
    };
    std::deque<PendingLocalScan> pending_local_scans_;
    rclcpp::TimerBase::SharedPtr local_scan_timer_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr front_ground_sub_;
    std::deque<std::pair<rclcpp::Time, front_obstacle::GroundProfile>> front_ground_;
    void FrontGroundCallback(const sensor_msgs::msg::PointCloud2 & msg);
    std::vector<grid_map::Index> FindFrontObstacleCells(
        const pcl::PointCloud<PointType> & cloud, const rclcpp::Time & stamp);

    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pubGlobalOccupancyGridMap_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pubLocalOccupancyGridMap_;
    rclcpp::Publisher<common::msg::GlobalTerrainCost>::SharedPtr pubGlobalTerrainCost_;

    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    std::atomic<bool> global_map_finished_{false};

    pcl::PointCloud<PointType>::Ptr global_map_laser_cloud_;
    pcl::PointCloud<PointType>::Ptr local_map_laser_cloud_;

private:
    bool transformCloudToFrame(
        const pcl::PointCloud<PointType>::Ptr & cloud,
        const std::string & source_frame,
        const std::string & target_frame,
        pcl::PointCloud<PointType> & transformed);
    void fillElevation(grid_map::GridMap & map, const pcl::PointCloud<PointType> & cloud);
    bool computeGlobalTerrain(grid_map::GridMap & map, const pcl::PointCloud<PointType> & cloud);
    double continuousHeightCost(double height) const;
    bool hasGroundSupport(const grid_map::GridMap & map, const grid_map::Index & index) const;
    void fillLocalContinuousCost(const tf2::Transform * to_global);
    bool applyGlobalClearance(const pcl::PointCloud<PointType> & cloud,
                              std::vector<int8_t> & costs);
    void ApplyGlobalObstacleCandidates(const pcl::PointCloud<PointType> & cloud,
                                       nav_msgs::msg::OccupancyGrid & grid) const;
    void publishGrid(grid_map::GridMap & map, const std::string & layer, double inflation,
                     const rclcpp::Time & stamp, bool global,
                     const std::vector<int8_t> * clearance_costs = nullptr,
                     const std::vector<grid_map::Index> & front_obstacle_cells = {},
                     const pcl::PointCloud<PointType> * global_cloud = nullptr);
};
