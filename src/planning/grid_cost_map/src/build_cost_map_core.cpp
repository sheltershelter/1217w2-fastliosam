#include "common/parameter_policy.hpp"
#include "common/terrain_cost.hpp"
#include "grid_cost_map/build_cost_map.h"
#include "grid_cost_map/internal_terrain_pass.h"
#include "grid_cost_map/local_terrain_geometry.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <grid_map_core/GridMapMath.hpp>
#include <opencv2/imgproc.hpp>

namespace
{
int8_t encodeTerrainCost(float value)
{
  return std::isfinite(value) ? std::lround(value * terrain_cost::lethal) : terrain_cost::unknown;
}

void writeContinuousTerrain(const grid_map::GridMap & map, const std::string & layer,
                            nav_msgs::msg::OccupancyGrid & msg)
{
  const auto & values = map.get(layer);
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    const auto unwrapped = grid_map::getIndexFromBufferIndex(*it, map.getSize(), map.getStartIndex());
    const auto linear = grid_map::getLinearIndexFromIndex(unwrapped, map.getSize());
    msg.data[msg.data.size() - 1 - linear] = encodeTerrainCost(values((*it)(0), (*it)(1)));
  }
}

void inflateContinuousTerrain(nav_msgs::msg::OccupancyGrid & msg, double radius)
{
  if (radius <= 0.0) return;
  const cv::Size size(msg.info.width, msg.info.height);
  cv::Mat1b clear(size, uchar{255});
  cv::Mat soft(size, CV_8UC1, cv::Scalar(0));
  for (std::size_t i = 0; i < msg.data.size(); ++i) {
    const int value = msg.data[i];
    if (value >= terrain_cost::hard_min) clear.data[i] = 0;
    else if (value > 0) soft.data[i] = value;
  }
  cv::Mat distance;
  cv::distanceTransform(clear, distance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  const float radius_cells = radius / msg.info.resolution;
  const int soft_steps = std::floor(radius_cells + 1e-6f);
  if (soft_steps > 0) {
    // Each crossed cell reduces a soft cost. The max keeps narrow peaks
    // intact, and the observation mask below preserves holes in the map.
    const int decay = (terrain_cost::soft_max + soft_steps) / (soft_steps + 1);
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_CROSS, cv::Size(3, 3));
    cv::Mat neighbor;
    for (int step = 0; step < soft_steps; ++step) {
      cv::dilate(soft, neighbor, kernel);
      cv::subtract(neighbor, cv::Scalar(decay), neighbor);
      cv::max(soft, neighbor, soft);
    }
  }
  const auto * distances = distance.ptr<float>();
  for (std::size_t i = 0; i < msg.data.size(); ++i) {
    if (distances[i] <= radius_cells + 1e-6f) msg.data[i] = terrain_cost::lethal;
    else if (msg.data[i] >= 0) msg.data[i] = std::max<int>(msg.data[i], soft.data[i]);
  }
}
}

// Scout_ws multi-layer terrain-cost algorithm, ported to ROS 2 grid_map.
BuildCostMap::BuildCostMap(const rclcpp::Node::SharedPtr & node, bool & success)
: node_(node), global_filters_("grid_map::GridMap"), local_filters_("grid_map::GridMap"),
  buffer_(node_->get_clock()), listener_(buffer_,node_)
{
  global_laser_cloud_topic_=parameter_policy::startup<std::string>(node_,"global_laser_cloud_topic","/global_laser_cloud_map");
  local_laser_cloud_topic_=parameter_policy::startup<std::string>(node_,"local_laser_cloud_topic","/all_lidars_preprocessed_ros");
  global_map_res_=parameter_policy::startup<double>(node_,"global_map_res_",0.4);
  local_map_res_=parameter_policy::startup<double>(node_,"local_map_res_",0.3);
  local_map_length_=parameter_policy::startup<double>(node_,"local_map_length_",30.0);
  global_inflation_radius_=parameter_policy::startup<double>(node_,"global_inflation_radius",0.4);
  local_inflation_radius_=parameter_policy::startup<double>(node_,"local_inflation_radius",0.6);
  local_ground_z_=parameter_policy::startup<double>(node_,"local_ground_z",-0.1225);
  enable_continuous_terrain_ = parameter_policy::startup<bool>(node_, "enable_continuous_terrain", false);
  terrain_height_dead_ = parameter_policy::startup<double>(node_, "terrain_height_dead_m", -1.0);
  terrain_height_lethal_ = parameter_policy::startup<double>(node_, "terrain_height_lethal_m", -1.0);
  const bool reliable_scan_input =
      parameter_policy::startup<bool>(node_, "terrain_reliable_scan_input", false);
  terrain_prior_tf_wait_sec_ =
      parameter_policy::startup<double>(node_, "terrain_prior_tf_wait_sec", 0.10);
  if (!std::isfinite(terrain_prior_tf_wait_sec_) || terrain_prior_tf_wait_sec_ < 0.0 ||
      terrain_prior_tf_wait_sec_ > 0.10)
    throw std::runtime_error("terrain_prior_tf_wait_sec must be in [0, 0.10]");
  enable_temporal_ground_prior_ =
      parameter_policy::startup<bool>(node_, "enable_temporal_ground_prior", false);
  enable_temporal_obstacle_review_ =
      parameter_policy::startup<bool>(node_, "enable_temporal_obstacle_review", false);
  if (enable_temporal_obstacle_review_ && !enable_temporal_ground_prior_)
    throw std::runtime_error("Temporal obstacle review requires temporal ground prior");
  enable_dynamic_obstacle_memory_ =
      parameter_policy::startup<bool>(node_, "enable_dynamic_obstacle_memory", false);
  if (enable_dynamic_obstacle_memory_ && !enable_temporal_obstacle_review_)
    throw std::runtime_error("Dynamic obstacle memory requires temporal obstacle review");
  gate_startup_history_ = parameter_policy::startup<bool>(node_, "gate_startup_history", false);
  if (gate_startup_history_ && !enable_dynamic_obstacle_memory_)
    throw std::runtime_error("gate_startup_history requires dynamic obstacle memory");
  enable_rear_history_review_ = parameter_policy::startup<bool>(node_, "enable_rear_history_review", false);
  if (enable_rear_history_review_ && (!gate_startup_history_ || !reliable_scan_input ||
      local_map_res_ != .30 || local_ground_z_ != -.1225))
    throw std::runtime_error("Rear history review requires gated W2 geometry and reliable scans");
  RCLCPP_INFO(node_->get_logger(), "Startup gate=%d rear history review=%d (5 scans)",
      int(gate_startup_history_), int(enable_rear_history_review_));
  temporal_ground_window_sec_ =
      parameter_policy::startup<double>(node_, "temporal_ground_window_sec", 8.0);
  temporal_ground_cost_ = parameter_policy::startup<int>(node_, "temporal_ground_cost", 20);
  temporal_hard_window_sec_ =
      parameter_policy::startup<double>(node_, "temporal_hard_window_sec", 2.0);
  if (!std::isfinite(temporal_hard_window_sec_) || temporal_hard_window_sec_ < 0.0 ||
      temporal_hard_window_sec_ > 8.0)
    throw std::runtime_error("temporal_hard_window_sec must be in [0, 8]");
  temporal_ground_max_age_sec_ =
      parameter_policy::startup<double>(node_, "temporal_ground_max_age_sec", 0.50);
  terrain_prior_tf_max_staleness_sec_ =
      parameter_policy::startup<double>(node_, "terrain_prior_tf_max_staleness_sec", 0.25);
  global_prior_allow_single_return_ =
      parameter_policy::startup<bool>(node_, "global_prior_allow_single_return", true);
  if (!std::isfinite(temporal_ground_max_age_sec_) || temporal_ground_max_age_sec_ < 0.10 ||
      temporal_ground_max_age_sec_ > 1.0 || !std::isfinite(terrain_prior_tf_max_staleness_sec_) ||
      terrain_prior_tf_max_staleness_sec_ < 0.0 || terrain_prior_tf_max_staleness_sec_ > 0.50)
    throw std::runtime_error("Invalid terrain prior age or TF staleness settings");
  if (!std::isfinite(temporal_ground_window_sec_) || temporal_ground_window_sec_ <= 0.0 ||
      temporal_ground_window_sec_ > 20.0 || temporal_ground_cost_ < 1 ||
      temporal_ground_cost_ > terrain_cost::soft_max ||
      (enable_temporal_ground_prior_ && (!enable_continuous_terrain_ || terrain_prior_tf_wait_sec_ <= 0.0)))
    throw std::runtime_error("Invalid temporal ground prior settings");
  terrain_global_gap_radius_ = parameter_policy::startup<double>(node_, "terrain_global_gap_radius_m", 0.0);
  terrain_global_gap_floor_span_ =
      parameter_policy::startup<double>(node_, "terrain_global_gap_floor_span_m", 0.18);
  terrain_global_gap_cost_ = parameter_policy::startup<int>(node_, "terrain_global_gap_cost", 60);
  if (enable_continuous_terrain_ &&
      (!std::isfinite(terrain_height_dead_) || !std::isfinite(terrain_height_lethal_) ||
       terrain_height_dead_ < 0.0 || terrain_height_lethal_ <= terrain_height_dead_)) {
    throw std::runtime_error("Continuous terrain requires explicit 0 <= terrain_height_dead_m < terrain_height_lethal_m");
  }
  if (enable_continuous_terrain_ &&
      (terrain_global_gap_radius_ < 0.0 || terrain_global_gap_floor_span_ < 0.0 ||
       terrain_global_gap_cost_ < 1 || terrain_global_gap_cost_ > terrain_cost::soft_max)) {
    throw std::runtime_error("Invalid continuous terrain global gap settings");
  }
  enable_global_obstacle_replan_ = parameter_policy::startup<bool>(node_, "enable_global_obstacle_replan", false);
  const bool enable_front_obstacle_layer =
      parameter_policy::startup<bool>(node_, "enable_front_obstacle_layer", false);
  const auto front_ground_topic = parameter_policy::startup<std::string>(
      node_, "front_ground_topic", "/rslidar_points_fairy");
  global_clearance_bounds_=parameter_policy::startup<std::vector<double>>(
    node_, "global_clearance_bounds", {});
  global_clearance_auto_=parameter_policy::startup<bool>(node_, "global_clearance_auto", false);
  global_overhead_clearance_=parameter_policy::startup<double>(node_, "global_overhead_clearance", 0.80);
  global_ground_obstacle_height_=parameter_policy::startup<double>(node_, "global_ground_obstacle_height", 0.10);
  if (global_clearance_auto_ && !global_clearance_bounds_.empty())
    throw std::runtime_error("Select automatic clearance or explicit clearance bounds");
  if (global_clearance_auto_ && global_overhead_clearance_ <= 0.0)
    throw std::runtime_error("Global overhead clearance must be positive");
  if (!global_clearance_bounds_.empty()) {
    const auto & b = global_clearance_bounds_;
    if (b.size() != 4 || !std::all_of(b.begin(), b.end(), [](double v) { return std::isfinite(v); }) ||
        b[0] >= b[1] || b[2] >= b[3])
      throw std::runtime_error("global_clearance_bounds must be [min_x, max_x, min_y, max_y] in map");
    if (global_ground_obstacle_height_ <= 0.0 || global_overhead_clearance_ <= global_ground_obstacle_height_)
      throw std::runtime_error("Invalid global clearance height band");
  }
  if (global_clearance_auto_ || !global_clearance_bounds_.empty()) {
    pubGlobalTerrainCost_ = node_->create_publisher<common::msg::GlobalTerrainCost>(
      "/grid_cost_map/global_terrain_cost", rclcpp::QoS(1).transient_local().reliable());
  }
  for(double v:{global_map_res_,local_map_res_,local_map_length_})
    if(!std::isfinite(v)||v<=0) throw std::runtime_error("Invalid terrain grid geometry");
  if (enable_continuous_terrain_ && terrain_global_gap_radius_ / global_map_res_ > 8.0)
    throw std::runtime_error("Continuous terrain global gap radius must not exceed 8 cells");
  for(double v:{global_inflation_radius_,local_inflation_radius_})
    if(!std::isfinite(v)||v<0||v>5) throw std::runtime_error("Invalid terrain inflation radius");
  if(global_inflation_radius_/global_map_res_>128 || local_inflation_radius_/local_map_res_>128)
    throw std::runtime_error("Terrain inflation radius must not exceed 128 cells");
  if(std::pow(local_map_length_/local_map_res_,2)>1e7)
    throw std::runtime_error("Local terrain grid exceeds 10000000 cells");
  if(!global_filters_.configure("global_map_filters",node_->get_node_logging_interface(),node_->get_node_parameters_interface()) ||
     !local_filters_.configure("local_map_filters",node_->get_node_logging_interface(),node_->get_node_parameters_interface()))
    throw std::runtime_error("Cannot configure legacy terrain filter chains; use the installed navigation YAML");
  enable_local_terrain_geometry_ =
      parameter_policy::startup<bool>(node_, "enable_local_terrain_geometry", false);
  terrain_step_ramp_allowance_deg_ =
      parameter_policy::startup<double>(node_, "terrain_step_ramp_allowance_deg", 12.0);
  terrain_single_point_cost_ = parameter_policy::startup<int>(node_, "terrain_single_point_cost", 0);
  terrain_single_point_min_neighbors_ =
      parameter_policy::startup<int>(node_, "terrain_single_point_min_neighbors", 3);
  temporal_ground_kalman_fusion_ =
      parameter_policy::startup<bool>(node_, "temporal_ground_kalman_fusion", false);
  temporal_ground_std_dead_m_ =
      parameter_policy::startup<double>(node_, "temporal_ground_std_dead_m", 0.025);
  if (!std::isfinite(terrain_step_ramp_allowance_deg_) || terrain_step_ramp_allowance_deg_ < 0.0 ||
      terrain_step_ramp_allowance_deg_ > 30.0 || terrain_single_point_cost_ < 0 ||
      terrain_single_point_cost_ > terrain_cost::soft_max || terrain_single_point_min_neighbors_ < 0 ||
      terrain_single_point_min_neighbors_ > 8 || !std::isfinite(temporal_ground_std_dead_m_) ||
      temporal_ground_std_dead_m_ <= 0.0 || temporal_ground_std_dead_m_ > 0.5)
    throw std::runtime_error("Invalid W2 local terrain settings");
  global_lethal_min_component_cells_ =
      parameter_policy::startup<int>(node_, "global_lethal_min_component_cells", 0);
  global_lethal_min_elevated_points_ =
      parameter_policy::startup<int>(node_, "global_lethal_min_elevated_points", 0);
  if (global_lethal_min_component_cells_ < 0 || global_lethal_min_component_cells_ > 100 ||
      global_lethal_min_elevated_points_ < 0 || global_lethal_min_elevated_points_ > 1000)
    throw std::runtime_error("Invalid global lethal component filter settings");
  parameter_policy::reject_unused_overrides(node_);
  parameter_callback_=node_->add_on_set_parameters_callback(
    [](const std::vector<rclcpp::Parameter> &) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful=false;
      result.reason="Terrain geometry and filter chains are startup-only; edit YAML and restart";
      return result;
    });
  for(const auto * layer:{"elevation_low","elevation_high","elevation"}) global_map_.add(layer);
  global_map_.setFrameId("map");
  for(const auto * layer:{"elevation_low","elevation_high","elevation","traversability"}) local_map_.add(layer);
  if (enable_local_terrain_geometry_) {
    for (const auto * layer : {"terrain_step", "terrain_roughness", "terrain_normal_x",
                              "terrain_normal_y", "terrain_normal_z"})
      local_map_.add(layer);
  }
  local_map_.setFrameId("veh");
  local_map_.setGeometry(grid_map::Length(local_map_length_,local_map_length_),local_map_res_);
  subGlobalLaserCloud_=node_->create_subscription<sensor_msgs::msg::PointCloud2>(global_laser_cloud_topic_,
    rclcpp::QoS(1).transient_local().reliable(),[this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){GlobalLaserCloudCallback(m);});
  auto scan_qos = rclcpp::SensorDataQoS();
  scan_qos.keep_last(enable_continuous_terrain_ ? 8 : 1);
  if (enable_continuous_terrain_ && reliable_scan_input) scan_qos.reliable();
  rclcpp::SubscriptionOptions scan_options;
  if (enable_continuous_terrain_) {
    scan_input_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    scan_options.callback_group = scan_input_group_;
  }
  subLocalLaserCloud_=node_->create_subscription<sensor_msgs::msg::PointCloud2>(local_laser_cloud_topic_,
    scan_qos,[this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){LocalLaserCloudCallback(m);}, scan_options);
  if (enable_continuous_terrain_)
    local_scan_timer_ = node_->create_wall_timer(std::chrono::milliseconds(5), [this] { DrainLocalScans(); });
  if (enable_temporal_ground_prior_) {
    const auto subscribe = [this, &scan_options, &scan_qos](const char * topic, CloudQueue & queue) {
      return node_->create_subscription<CloudMessage>(topic, scan_qos,
          [&queue, this](CloudMessage::ConstSharedPtr message) {
            if (message->header.frame_id != "veh") return;
            std::lock_guard<std::mutex> lock(scan_queue_mutex_);
            if (!global_map_finished_) return;
            queue.push_back(std::move(message));
            if (queue.size() > 8) queue.pop_front();
          }, scan_options);
    };
    temporal_ground_sub_ = subscribe("/all_lidars_preprocessed_ground_ros", temporal_ground_scans_);
    temporal_non_ground_sub_ =
        subscribe("/all_lidars_preprocessed_without_ground_ros", temporal_non_ground_scans_);
  }
  if (enable_front_obstacle_layer) {
    front_ground_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        front_ground_topic, rclcpp::SensorDataQoS().keep_last(2),
        [this](const sensor_msgs::msg::PointCloud2 & msg) { FrontGroundCallback(msg); });
  }
  pubGlobalOccupancyGridMap_=node_->create_publisher<nav_msgs::msg::OccupancyGrid>("/grid_cost_map/global_occupancy_grid_map",rclcpp::QoS(1).transient_local().reliable());
  pubLocalOccupancyGridMap_=node_->create_publisher<nav_msgs::msg::OccupancyGrid>("/grid_cost_map/local_occupancy_grid_map",rclcpp::QoS(1));
  pub_global_layers_=node_->create_publisher<grid_map_msgs::msg::GridMap>("/grid_cost_map/global_grid_map",rclcpp::QoS(1).transient_local().reliable());
  pub_local_layers_=node_->create_publisher<grid_map_msgs::msg::GridMap>("/grid_cost_map/local_grid_map",rclcpp::QoS(1));
  global_map_finished_=false;
  success=true;
  RCLCPP_INFO(node_->get_logger(),"Scout legacy terrain filters active (elevation/slope/roughness/edges)");
}

void BuildCostMap::fillElevation(grid_map::GridMap & map,const pcl::PointCloud<PointType> & cloud)
{
  if (enable_continuous_terrain_) map.add("terrain_observation_count", 0.0);
  auto & low = map["elevation_low"];
  auto & high = map["elevation_high"];
  auto & elevation = map["elevation"];
  auto * count = enable_continuous_terrain_ ? &map["terrain_observation_count"] : nullptr;
  low.setConstant(NAN);
  high.setConstant(NAN);
  elevation.setConstant(NAN);
  for (const auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    grid_map::Index index;
    if (!map.getIndex(grid_map::Position(p.x, p.y), index)) continue;
    const int x = index(0), y = index(1);
    if (count) ++(*count)(x, y);
    auto & lo = low(x, y);
    auto & hi = high(x, y);
    if (!std::isfinite(lo) || p.z < lo) lo = p.z;
    if (!std::isfinite(hi) || p.z > hi) hi = p.z;
  }
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    const int x = (*it)(0), y = (*it)(1);
    if (std::isfinite(low(x, y))) elevation(x, y) = high(x, y) - low(x, y);
  }
}

void BuildCostMap::publishGrid(grid_map::GridMap & map,const std::string & layer,double inflation,
                              const rclcpp::Time & stamp,bool global,
                              const std::vector<int8_t> * clearance_costs,
                              const std::vector<grid_map::Index> & front_obstacle_cells,
                              const pcl::PointCloud<PointType> * global_cloud)
{
  map.setTimestamp(stamp.nanoseconds());
  nav_msgs::msg::OccupancyGrid msg;
  grid_map::GridMapRosConverter::toOccupancyGrid(map,layer,0,1,msg);
  msg.header.stamp=stamp;
  if (enable_continuous_terrain_) {
    writeContinuousTerrain(map, layer, msg);
    inflateContinuousTerrain(msg, inflation);
  } else {
    // Preserve graded terrain costs and unknown cells; circular maximum inflation.
    const int radius=static_cast<int>(std::ceil(inflation/msg.info.resolution-1e-9));
    if(radius>0) {
      cv::Mat costs(msg.info.height,msg.info.width,CV_8UC1,cv::Scalar(0));
      for(std::size_t i=0;i<msg.data.size();++i) costs.data[i]=std::max<int>(0,msg.data[i]);
      cv::dilate(costs,costs,cv::getStructuringElement(cv::MORPH_ELLIPSE,cv::Size(2*radius+1,2*radius+1)));
      for(std::size_t i=0;i<msg.data.size();++i)
        if(msg.data[i]>=0||costs.data[i]>0) msg.data[i]=costs.data[i];
    }
  }
  // Mark the detected cells after terrain inflation. The local planner's
  // footprint check still applies to these occupied cells.
  for (const auto & index : front_obstacle_cells) {
    const auto unwrapped = grid_map::getIndexFromBufferIndex(index, map.getSize(), map.getStartIndex());
    const auto linear = grid_map::getLinearIndexFromIndex(unwrapped, map.getSize());
    // OccupancyGrid serializes the grid_map cells in reverse linear order.
    msg.data[msg.data.size() - 1 - linear] = 100;
    map.at(layer, index) = 1.0;
  }
  if (global_cloud && enable_global_obstacle_replan_) ApplyGlobalObstacleCandidates(*global_cloud, msg);
  if(global) {
    auto layers=grid_map::GridMapRosConverter::toMessage(map);
    pubGlobalOccupancyGridMap_->publish(msg);
    pub_global_layers_->publish(std::move(layers));
    if (clearance_costs) {
      common::msg::GlobalTerrainCost terrain;
      terrain.baseline = std::move(msg);
      terrain.clearance_costs = *clearance_costs;
      pubGlobalTerrainCost_->publish(terrain);
    }
  }
  else {
    pubLocalOccupancyGridMap_->publish(msg);
    if (pub_local_layers_->get_subscription_count() > 0)
      pub_local_layers_->publish(grid_map::GridMapRosConverter::toMessage(map));
  }
}

void BuildCostMap::GlobalLaserCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (enable_continuous_terrain_) {
    std::lock_guard<std::mutex> lock(scan_queue_mutex_);
    global_map_finished_ = false;
    front_ground_.clear();
    // A replacement global map can change the meaning of the map frame.
    temporal_cells_.clear();
    obstacle_memory_.clear();
    rear_review_.clear();
    startup_history_ = {};
    startup_hard_.clear();
    last_temporal_scan_ = 0;
    pending_local_scans_.clear();
    temporal_ground_scans_.clear();
    temporal_non_ground_scans_.clear();
  }
  auto invalidate=[this]() {
    global_map_finished_=false;
    nav_msgs::msg::OccupancyGrid m;
    m.header.frame_id="map";
    m.header.stamp=node_->now();
    pubGlobalOccupancyGridMap_->publish(m);
    if (pubGlobalTerrainCost_) {
      common::msg::GlobalTerrainCost terrain;
      terrain.baseline = std::move(m);
      pubGlobalTerrainCost_->publish(terrain);
    }
  };
  auto raw=std::make_shared<pcl::PointCloud<PointType>>(); pcl::fromROSMsg(*msg,*raw);
  pcl::PointCloud<PointType> cloud;
  if(!transformCloudToFrame(raw,msg->header.frame_id,"map",cloud)||cloud.empty()) {invalidate();return;}
  PointType lo,hi; pcl::getMinMax3D(cloud,lo,hi);
  if((hi.x-lo.x+2)*(hi.y-lo.y+2)/std::pow(global_map_res_,2)>1e7) {invalidate();return;}
  global_map_.setGeometry(grid_map::Length(hi.x-lo.x+2,hi.y-lo.y+2),global_map_res_,
                         grid_map::Position((lo.x+hi.x)/2,(lo.y+hi.y)/2));
  std::vector<int8_t> clearance_costs;
  if (global_clearance_auto_) {
    if (!applyGlobalClearance(cloud, clearance_costs)) {invalidate();return;}
  } else {
    if (!computeGlobalTerrain(global_map_, cloud)) {invalidate();return;}
    if (pubGlobalTerrainCost_ && !applyGlobalClearance(cloud, clearance_costs)) {invalidate();return;}
  }
  publishGrid(global_map_, "traversability", global_inflation_radius_, node_->now(), true,
              pubGlobalTerrainCost_ ? &clearance_costs : nullptr, {}, &cloud);
  global_map_finished_=true;
}

bool BuildCostMap::computeGlobalTerrain(grid_map::GridMap & map, const pcl::PointCloud<PointType> & cloud)
{
  fillElevation(map, cloud);
  if (!global_filters_.update(map, map)) return false;
  if (enable_continuous_terrain_) {
    constexpr double soft_max = double(terrain_cost::soft_max) / terrain_cost::lethal;
    const auto & elevation = map["elevation"];
    const auto & elevation_fill = map["elevation_fill"];
    const auto & traversability_raw = map["traversability_raw"];
    auto & traversability = map["traversability"];
    const auto size = map.getSize();
    const auto start_index = map.getStartIndex();
    const int rows = size(0), cols = size(1);
    const auto linear = [&](const grid_map::Index & index) {
      const auto u = grid_map::getIndexFromBufferIndex(index, size, start_index);
      return static_cast<std::size_t>(u(0)) * cols + u(1);
    };
    const bool filter_global_lethal =
        global_lethal_min_component_cells_ > 0 || global_lethal_min_elevated_points_ > 0;
    std::vector<std::uint8_t> confirmed_lethal;
    if (filter_global_lethal) {
      const auto & elevation_low = map["elevation_low"];
      const auto n = static_cast<std::size_t>(rows) * cols;
      std::vector<std::uint8_t> lethal_mask(n, 0);
      std::vector<int> elevated_counts(n, 0);
      for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
        if (continuousHeightCost(elevation((*it)(0), (*it)(1))) >= 1.0) lethal_mask[linear(*it)] = 1;
      }
      constexpr double point_height_roundoff = 1e-6;
      for (const auto & p : cloud) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        grid_map::Index index;
        if (!map.getIndex(grid_map::Position(p.x, p.y), index)) continue;
        const float z_lo = elevation_low(index(0), index(1));
        if (!std::isfinite(z_lo)) continue;
        if (static_cast<double>(p.z) - z_lo + point_height_roundoff >= terrain_height_lethal_)
          ++elevated_counts[linear(index)];
      }
      std::size_t demoted_cells = 0, demoted_components = 0;
      confirmed_lethal = local_terrain::filterGlobalLethalComponents(
          rows, cols, lethal_mask, elevated_counts, global_lethal_min_component_cells_,
          global_lethal_min_elevated_points_, &demoted_cells, &demoted_components);
      RCLCPP_INFO(node_->get_logger(),
          "Global lethal component filter: demoted %zu cells in %zu sparse components "
          "(min_cells=%d, min_elevated_pts=%d)", demoted_cells, demoted_components,
          global_lethal_min_component_cells_, global_lethal_min_elevated_points_);
    }
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const int r = (*it)(0), c = (*it)(1);
      double height_cost = continuousHeightCost(elevation(r, c));
      auto & cost = traversability(r, c);
      if (!std::isfinite(height_cost) && terrain_global_gap_radius_ > 0.0 &&
          std::isfinite(elevation_fill(r, c)) && hasGroundSupport(map, *it)) {
        height_cost = double(terrain_global_gap_cost_) / terrain_cost::lethal;
      }
      if (height_cost >= 1.0 && filter_global_lethal && !confirmed_lethal[linear(*it)]) {
        // Keep the smoothed feature cost, not the isolated height spike.
        cost = std::isfinite(cost) ? std::fmin(std::fmax(cost, 0.0), soft_max) : 0.0;
      } else if (std::isfinite(height_cost) && height_cost < 1.0) {
        const double feature_cost = std::fmax(cost, traversability_raw(r, c));
        cost = std::fmax(height_cost, std::fmin(std::fmax(feature_cost, 0.0), soft_max));
      } else {
        cost = height_cost;
      }
    }
    return true;
  }
  // Keep the legacy distinction between unobserved terrain and traversable terrain.
  for(grid_map::GridMapIterator it(map);!it.isPastEnd();++it)
    if(!std::isfinite(map.at("elevation_fill",*it)))
      map.at("traversability",*it)=std::isfinite(map.at("edges",*it)) ?
        0.3*map.at("edges",*it) : NAN;
  return true;
}

bool BuildCostMap::hasGroundSupport(const grid_map::GridMap & map, const grid_map::Index & index) const
{
  grid_map::Position center;
  map.getPosition(index, center);
  std::array<int, 4> sectors{};
  int count = 0;
  double low = std::numeric_limits<double>::infinity();
  double high = -low;
  for (grid_map::CircleIterator it(map, center, terrain_global_gap_radius_); !it.isPastEnd(); ++it) {
    const double ground = map.at("elevation_low", *it);
    const double height = map.at("elevation", *it);
    if (!std::isfinite(ground) || continuousHeightCost(height) == 1.0) continue;
    low = std::min(low, ground);
    high = std::max(high, ground);
    grid_map::Position sample;
    map.getPosition(*it, sample);
    const double dx = (sample.x() - center.x()) / map.getResolution();
    const double dy = (sample.y() - center.y()) / map.getResolution();
    constexpr double epsilon = 1e-6;
    if (dx >= -epsilon && dy >= -epsilon) ++sectors[0];
    if (dx >= -epsilon && dy <= epsilon) ++sectors[1];
    if (dx <= epsilon && dy >= -epsilon) ++sectors[2];
    if (dx <= epsilon && dy <= epsilon) ++sectors[3];
    ++count;
  }
  return count >= 6 && high - low <= terrain_global_gap_floor_span_ &&
      std::all_of(sectors.begin(), sectors.end(), [](int value) { return value >= 2; });
}

double BuildCostMap::continuousHeightCost(double height) const
{
  if (!std::isfinite(height)) return NAN;
  if (height < terrain_height_dead_) return 0.0;
  constexpr double point_height_roundoff = 1e-6;
  if (height + point_height_roundoff >= terrain_height_lethal_) return 1.0;
  const double fraction = (height - terrain_height_dead_) / (terrain_height_lethal_ - terrain_height_dead_);
  return (1.0 + (terrain_cost::soft_max - 1) * fraction) / terrain_cost::lethal;
}

void BuildCostMap::fillLocalContinuousCost(const tf2::Transform * to_global)
{
  const double corner = 0.499 * local_map_.getResolution();
  const std::array<grid_map::Position, 5> offsets{{
      {0.0, 0.0}, {-corner, -corner}, {-corner, corner}, {corner, -corner}, {corner, corner}}};
  const bool global_normals = enable_local_terrain_geometry_ && global_map_.exists("normal_vectors_x") &&
      global_map_.exists("normal_vectors_y") && global_map_.exists("normal_vectors_z");
  const auto * global_count = to_global ? &global_map_.get("terrain_observation_count") : nullptr;
  const auto * global_cost = to_global ? &global_map_.get("traversability") : nullptr;
  const auto * gx = global_normals ? &global_map_.get("normal_vectors_x") : nullptr;
  const auto * gy = global_normals ? &global_map_.get("normal_vectors_y") : nullptr;
  const auto * gz = global_normals ? &global_map_.get("normal_vectors_z") : nullptr;
  const auto queryGlobalPrior = [&](const grid_map::Position & center, double & cost,
                                    bool & has_normal, tf2::Vector3 & normal) {
    if (!to_global) return false;
    unsigned supported = 0;
    cost = 0.0;
    grid_map::Index center_index;
    for (const auto & offset : offsets) {
      const auto p = *to_global * tf2::Vector3(center.x() + offset.x(), center.y() + offset.y(), local_ground_z_);
      grid_map::Index index;
      const bool inside = global_map_.getIndex(grid_map::Position(p.x(), p.y()), index);
      const double sampled_cost = inside ? (*global_cost)(index(0), index(1)) : NAN;
      const double observations = inside ? (*global_count)(index(0), index(1)) : 0.0;
      const bool has_support = global_prior_allow_single_return_ ?
          (observations >= 1 || (terrain_global_gap_radius_ > 0.0 && sampled_cost < 1.0)) :
          observations >= 2;
      if (!inside || !has_support || !std::isfinite(sampled_cost)) {
        if (&offset == &offsets.front()) return false;
        continue;
      }
      if (&offset == &offsets.front()) center_index = index;
      ++supported;
      cost = std::max(cost, sampled_cost);
    }
    if (supported < 3) return false;
    if (global_normals) {
      const int x = center_index(0), y = center_index(1);
      const tf2::Vector3 n((*gx)(x, y),
                           (*gy)(x, y),
                           (*gz)(x, y));
      if (std::isfinite(n.x() + n.y() + n.z())) {
        normal = to_global->getBasis().transpose() * n;
        has_normal = true;
      }
    }
    return true;
  };
  std::vector<std::uint8_t> consistent_neighbors;
  if (enable_local_terrain_geometry_)
    local_terrain::computeLocalTerrainGeometry(local_map_, {local_ground_z_, terrain_height_dead_,
        terrain_height_lethal_, terrain_step_ramp_allowance_deg_, 0.35}, &consistent_neighbors);
  const auto & elevation = local_map_.get("elevation");
  const auto & count = local_map_.get("terrain_observation_count");
  auto & traversability = local_map_["traversability"];
  const auto * step = enable_local_terrain_geometry_ ? &local_map_.get("terrain_step") : nullptr;
  const auto * rough = enable_local_terrain_geometry_ ? &local_map_.get("terrain_roughness") : nullptr;
  auto * nx = enable_local_terrain_geometry_ ? &local_map_["terrain_normal_x"] : nullptr;
  auto * ny = enable_local_terrain_geometry_ ? &local_map_["terrain_normal_y"] : nullptr;
  auto * nz = enable_local_terrain_geometry_ ? &local_map_["terrain_normal_z"] : nullptr;
  const auto cols = local_map_.getSize()(1);
  for (grid_map::GridMapIterator it(local_map_); !it.isPastEnd(); ++it) {
    const int x = (*it)(0), y = (*it)(1);
    double height = elevation(x, y);
    if (step && std::isfinite(height)) {
      height = std::fmax(height, (*step)(x, y));
      height = std::fmax(height, (*rough)(x, y));
    }
    double cost = continuousHeightCost(height);
    const bool weak_point = step && terrain_single_point_cost_ > 0 && cost < 1.0 && count(x, y) <= 1.5f &&
        consistent_neighbors[static_cast<std::size_t>(x) * cols + y] < terrain_single_point_min_neighbors_;
    if (weak_point || (!std::isfinite(cost) && to_global)) {
      grid_map::Position center;
      local_map_.getPosition(*it, center);
      double prior_cost = 0.0;
      bool has_normal = false;
      tf2::Vector3 normal;
      const bool supported = queryGlobalPrior(center, prior_cost, has_normal, normal);
      if (weak_point) {
        cost = std::max(cost, supported ? prior_cost : double(terrain_single_point_cost_) / terrain_cost::lethal);
      } else if (supported) {
        cost = prior_cost;
        if (has_normal) {
          (*nx)(x, y) = normal.x();
          (*ny)(x, y) = normal.y();
          (*nz)(x, y) = normal.z();
        }
      }
    }
    traversability(x, y) = cost;
  }
}

bool BuildCostMap::applyGlobalClearance(const pcl::PointCloud<PointType> & cloud,
                                       std::vector<int8_t> & costs)
{
  // Use the lowest return only as a seed. Require a cluster near it and
  // agreement with neighboring cells before dropping an elevated return.
  constexpr double seed_band = 0.10;
  constexpr double ground_point_band = 0.09;
  constexpr double neighbor_height_tolerance = 0.12;
  constexpr int support_radius_cells = 2;
  constexpr int minimum_neighbors = 4;
  constexpr int minimum_surface_cells = 6;
  constexpr int minimum_ground_returns = 2;
  constexpr double surface_point_tolerance = 0.075;
  constexpr double ground_support_resolution = 0.4;
  // Point heights are float32. Keep returns at the threshold despite rounding.
  constexpr double height_roundoff = 1e-6;
  struct GroundCell {
    std::vector<float> samples;
    double reference = 0.0;
    int ground_points = 0;
    bool supported = false;
    bool has_low_obstacle = false;
  };
  struct FineCell {
    double reference = std::numeric_limits<double>::quiet_NaN();
    double ground = std::numeric_limits<double>::quiet_NaN();
  };

  const auto size = global_map_.getSize();
  const bool use_fine_clearance = global_clearance_auto_ &&
      global_map_res_ < ground_support_resolution - 1e-6;
  grid_map::GridMap support_map;
  if (use_fine_clearance) {
    auto length = global_map_.getLength();
    for (int dim = 0; dim < length.size(); ++dim) {
      length(dim) = std::ceil(length(dim) / ground_support_resolution - 1e-9) *
          ground_support_resolution;
    }
    support_map.setGeometry(length, ground_support_resolution, global_map_.getPosition());
    for (const auto * layer : {"elevation_low", "elevation_high", "elevation"}) {
      support_map.add(layer);
    }
    fillElevation(support_map, cloud);
  } else if (global_clearance_auto_) {
    fillElevation(global_map_, cloud);
  }
  const auto & ground_map = use_fine_clearance ? support_map : global_map_;
  const auto ground_size = ground_map.getSize();
  const auto & b = global_clearance_bounds_;
  const auto in_bounds = [&](const grid_map::Position & p, double margin) {
    return global_clearance_auto_ ||
      (p.x() >= b[0]-margin && p.x() <= b[1]+margin &&
       p.y() >= b[2]-margin && p.y() <= b[3]+margin);
  };
  const auto offset = [](const grid_map::Index & i, const grid_map::Size & size) {
    return static_cast<std::size_t>(size(1)-1-i(1)) * size(0) + (size(0)-1-i(0));
  };
  const auto ground_offset = [&](const grid_map::Index & index) {
    return offset(index, ground_size);
  };
  std::unordered_map<std::size_t, GroundCell> cells;
  const double margin = (support_radius_cells + 1) * global_map_res_;
  for (const auto & p : cloud) {
    const grid_map::Position xy(p.x, p.y);
    grid_map::Index index;
    if (in_bounds(xy, margin) && ground_map.getIndex(xy, index) &&
        static_cast<double>(p.z)-ground_map.at("elevation_low", index) <= seed_band)
      cells[ground_offset(index)].samples.push_back(p.z);
  }
  for (auto & entry : cells) {
    auto & cell = entry.second;
    auto & v = cell.samples;
    std::sort(v.begin(), v.end());
    cell.reference = (static_cast<double>(v[(v.size()-1)/2]) + v[v.size()/2]) / 2.0;
    cell.ground_points = std::count_if(v.begin(), v.end(), [&](float z) {
      return z-cell.reference <= ground_point_band;
    });
  }
  if (global_clearance_auto_) {
    // Compute each local road surface against the original seed heights.
    // Updating all references in a second pass makes this independent of point order.
    std::unordered_map<std::size_t, double> surfaces;
    for (grid_map::GridMapIterator it(ground_map); !it.isPastEnd(); ++it) {
      const auto k = ground_offset(*it);
      if (cells.find(k) == cells.end()) continue;
      std::array<double, 9> heights;
      int count = 0;
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          const grid_map::Index near((*it)(0)+dx, (*it)(1)+dy);
          if ((near < 0).any() || (near >= ground_size).any()) continue;
          const auto neighbor = cells.find(ground_offset(near));
          if (neighbor != cells.end()) heights[count++] = neighbor->second.reference;
        }
      }
      if (count < minimum_surface_cells) continue;
      std::sort(heights.begin(), heights.begin()+count);
      const double height = (heights[(count-1)/2]+heights[count/2])/2.0;
      const auto agreeing = std::count_if(heights.begin(), heights.begin()+count, [&](double z) {
        return std::abs(z-height) < neighbor_height_tolerance;
      });
      if (agreeing >= minimum_surface_cells) surfaces.emplace(k, height);
    }
    for (auto & entry : cells) entry.second.ground_points = 0;
    for (const auto & entry : surfaces) cells.at(entry.first).reference = entry.second;
    for (const auto & p : cloud) {
      grid_map::Index index;
      if (!ground_map.getIndex(grid_map::Position(p.x, p.y), index)) continue;
      const auto k = ground_offset(index);
      const auto surface = surfaces.find(k);
      if (surface != surfaces.end() && std::abs(p.z-surface->second) <= surface_point_tolerance)
        ++cells.at(k).ground_points;
    }
    for (auto & entry : cells)
      entry.second.supported = entry.second.ground_points >= minimum_ground_returns;
  } else for (grid_map::GridMapIterator it(global_map_); !it.isPastEnd(); ++it) {
    grid_map::Position xy;
    global_map_.getPosition(*it, xy);
    if (!in_bounds(xy, 0.0)) continue;
    auto cell = cells.find(ground_offset(*it));
    if (cell == cells.end() || cell->second.ground_points < 2) continue;
    int neighbors = 0;
    const double seed = global_map_.at("elevation_low", *it);
    for (int dx = -support_radius_cells; dx <= support_radius_cells; ++dx) {
      for (int dy = -support_radius_cells; dy <= support_radius_cells; ++dy) {
        if (dx*dx+dy*dy == 0 || dx*dx+dy*dy > support_radius_cells*support_radius_cells) continue;
        const grid_map::Index near((*it)(0)+dx, (*it)(1)+dy);
        if ((near < 0).any() || (near >= size).any()) continue;
        auto neighbor = cells.find(ground_offset(near));
        if (neighbor != cells.end() && neighbor->second.ground_points >= 2 &&
            std::abs(seed-global_map_.at("elevation_low", near)) < neighbor_height_tolerance)
          ++neighbors;
      }
    }
    cell->second.supported = neighbors >= minimum_neighbors;
  }

  std::vector<FineCell> fine_cells;
  if (use_fine_clearance) {
    fine_cells.resize(static_cast<std::size_t>(size(0)) * size(1));
    // Confirm the ground on the original physical scale. Still require a
    // return from the ground in each fine cell that can receive clearance.
    for (const auto & p : cloud) {
      const grid_map::Position xy(p.x, p.y);
      grid_map::Index fine_index, support_index;
      grid_map::Position fine_center;
      if (!global_map_.getIndex(xy, fine_index) || !global_map_.getPosition(fine_index, fine_center) ||
          !ground_map.getIndex(fine_center, support_index)) continue;
      const auto support = cells.find(ground_offset(support_index));
      if (support == cells.end() || !support->second.supported) continue;
      auto & fine = fine_cells[offset(fine_index, size)];
      fine.reference = support->second.reference;
      if (std::abs(p.z - fine.reference) <= surface_point_tolerance) {
        fine.ground = std::fmin(fine.ground, p.z);
      }
    }
  }

  pcl::PointCloud<PointType> filtered;
  filtered.reserve(cloud.size());
  std::size_t removed = 0;
  const double overhead_threshold = global_overhead_clearance_ +
      (global_clearance_auto_ ? height_roundoff : 0.0);
  for (const auto & p : cloud) {
    const grid_map::Position xy(p.x, p.y);
    grid_map::Index index;
    if (use_fine_clearance && global_map_.getIndex(xy, index)) {
      const auto k = offset(index, size);
      const auto & fine = fine_cells[k];
      const double floor_high = std::fmax(fine.reference, fine.ground);
      if (std::isfinite(fine.ground) && p.z - floor_high > overhead_threshold) {
        ++removed;
        continue;
      }
    } else if (!use_fine_clearance && in_bounds(xy, global_map_res_) && global_map_.getIndex(xy, index)) {
      auto cell = cells.find(ground_offset(index));
      if (cell != cells.end() && cell->second.supported) {
        const double height = p.z-cell->second.reference;
        if (height > overhead_threshold) {
          ++removed;
          continue;
        }
        if (!global_clearance_auto_ && height > global_ground_obstacle_height_)
          cell->second.has_low_obstacle = true;
      }
    }
    filtered.push_back(p);
  }

  costs.assign(static_cast<std::size_t>(size(0))*size(1), -1);
  if (global_clearance_auto_) {
    // The filtered point cloud goes through the same terrain filters and inflation
    // as the baseline. The terrain message carries no grid-level overrides.
    RCLCPP_INFO(node_->get_logger(), "Automatic global clearance: removed %zu overhead returns from %zu input points.",
                removed, cloud.size());
    return computeGlobalTerrain(global_map_, filtered);
  }
  if (removed == 0) {
    RCLCPP_WARN(node_->get_logger(), "Global clearance region has no supported overhead returns; using baseline costs.");
    return true;
  }
  grid_map::GridMap adjusted = global_map_;
  {
    const legacy_grid_map::InternalTerrainPass internal_pass;
    if (!computeGlobalTerrain(adjusted, filtered)) return false;
  }
  nav_msgs::msg::OccupancyGrid raw;
  grid_map::GridMapRosConverter::toOccupancyGrid(adjusted, "traversability", 0, 1, raw);
  if (enable_continuous_terrain_) {
    writeContinuousTerrain(adjusted, "traversability", raw);
    for (const auto & entry : cells) {
      if (entry.second.has_low_obstacle) raw.data[entry.first] = terrain_cost::lethal;
    }
    inflateContinuousTerrain(raw, global_inflation_radius_);
  }
  std::size_t protected_cells = 0;
  for (grid_map::GridMapIterator it(global_map_); !it.isPastEnd(); ++it) {
    grid_map::Position xy;
    global_map_.getPosition(*it, xy);
    const auto k = offset(*it, size);
    if (!in_bounds(xy, 0.0) || !std::isfinite(global_map_.at("traversability", *it))) continue;
    const auto cell = cells.find(k);
    if (cell != cells.end() && cell->second.has_low_obstacle) {
      costs[k] = 100;
      ++protected_cells;
    } else if (raw.data[k] >= 0) {
      costs[k] = raw.data[k];
    }
  }
  RCLCPP_INFO(node_->get_logger(), "Global clearance: filtered %zu overhead points, protected %zu low-obstacle cells.",
              removed, protected_cells);
  return true;
}

void BuildCostMap::LocalLaserCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if(!global_map_finished_) return;
  if (!enable_continuous_terrain_) {
    ProcessLocalScan(*msg, nullptr);
    return;
  }
  std::lock_guard<std::mutex> lock(scan_queue_mutex_);
  if (!global_map_finished_) return;
  if (pending_local_scans_.size() >= 8) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
        "Local terrain scan queue full; discarding oldest stamp %d.%09u",
        pending_local_scans_.front().message->header.stamp.sec,
        pending_local_scans_.front().message->header.stamp.nanosec);
    pending_local_scans_.pop_front();
  }
  pending_local_scans_.push_back({msg, std::chrono::steady_clock::now()});
}

void BuildCostMap::DrainLocalScans()
{
  CloudMessage::ConstSharedPtr combined, ground, non_ground;
  tf2::Transform to_global;
  bool has_pose = false, tf_fallback = false;
  {
    std::lock_guard<std::mutex> lock(scan_queue_mutex_);
    if (pending_local_scans_.empty()) return;
    const auto & scan = pending_local_scans_.front();
    const rclcpp::Time stamp(scan.message->header.stamp);
    if (stamp.nanoseconds() > 0) {
      try {
        tf2::fromMsg(buffer_.lookupTransform("map", "veh", stamp).transform, to_global);
        has_pose = true;
      } catch (const tf2::TransformException &) {
        // The NDT callback may still be working on this same scan.
      }
    }
    const auto waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - scan.queued_at);
    ground = enable_temporal_ground_prior_ ? ScanAt(temporal_ground_scans_, stamp) : nullptr;
    non_ground =
        enable_temporal_ground_prior_ ? ScanAt(temporal_non_ground_scans_, stamp) : nullptr;
    const bool missing_inputs = !has_pose || (enable_temporal_ground_prior_ && (!ground || !non_ground));
    if (missing_inputs && stamp.nanoseconds() > 0 &&
        waited.count() < terrain_prior_tf_wait_sec_) return;
    if (!has_pose && stamp.nanoseconds() > 0 && waited.count() >= terrain_prior_tf_wait_sec_ &&
        terrain_prior_tf_max_staleness_sec_ > 0.0) {
      try {
        const auto latest = buffer_.lookupTransform("map", "veh", tf2::TimePointZero);
        if (std::abs((stamp - rclcpp::Time(latest.header.stamp)).seconds()) <=
            terrain_prior_tf_max_staleness_sec_) {
          tf2::fromMsg(latest.transform, to_global);
          has_pose = true;
          tf_fallback = true;
        }
      } catch (const tf2::TransformException &) {
        // Without a sufficiently recent pose, publish live data only.
      }
    }
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
        "Terrain prior TF: has_pose=%d wait_ms=%.1f tf_fallback=%d",
        has_pose, waited.count() * 1000.0, tf_fallback);
    combined = scan.message;
    pending_local_scans_.pop_front();
  }
  ProcessLocalScan(*combined, has_pose ? &to_global : nullptr, ground.get(), non_ground.get(),
                   has_pose && !tf_fallback);
}

void BuildCostMap::ProcessLocalScan(const CloudMessage & msg, const tf2::Transform * to_global,
                                   const CloudMessage * ground, const CloudMessage * non_ground,
                                   bool exact_pose)
{
  auto raw=std::make_shared<pcl::PointCloud<PointType>>(); pcl::fromROSMsg(msg,*raw);
  pcl::PointCloud<PointType> cloud;
  if(!transformCloudToFrame(raw,msg.header.frame_id,"veh",cloud)) {
    nav_msgs::msg::OccupancyGrid invalid; invalid.header.frame_id="veh"; invalid.header.stamp=msg.header.stamp;
    pubLocalOccupancyGridMap_->publish(invalid);return;
  }
  fillElevation(local_map_,cloud);
  const rclcpp::Time stamp(msg.header.stamp);
  if (enable_continuous_terrain_) {
    fillLocalContinuousCost(to_global);
  } else {
    for(grid_map::GridMapIterator it(local_map_);!it.isPastEnd();++it) {
      const double height=local_map_.at("elevation",*it);
      local_map_.at("traversability",*it)=!std::isfinite(height)||height<0.1 ? 0.0 :
        (height>=1.0 ? 1.0 : std::max(0.0,1-std::pow(height-1,2)/0.81));
    }
    if(!local_filters_.update(local_map_,local_map_)) return;
  }
  auto front_obstacle_cells = front_ground_sub_ ? FindFrontObstacleCells(cloud, stamp)
                                               : std::vector<grid_map::Index>{};
  if (enable_temporal_ground_prior_)
    UpdateTemporalGround(stamp, to_global, ground, non_ground, front_obstacle_cells, exact_pose);
  publishGrid(local_map_, "traversability", local_inflation_radius_, stamp, false,
              nullptr, front_obstacle_cells);
}

void BuildCostMap::FrontGroundCallback(const sensor_msgs::msg::PointCloud2 & msg)
{
  if (!global_map_finished_ || msg.header.frame_id.empty()) return;
  tf2::Transform to_vehicle;
  to_vehicle.setIdentity();
  if (msg.header.frame_id != "veh") {
    try {
      const auto source = msg.header.frame_id.front() == '/' ?
          msg.header.frame_id.substr(1) : msg.header.frame_id;
      tf2::fromMsg(buffer_.lookupTransform("veh", source, rclcpp::Time(msg.header.stamp)).transform, to_vehicle);
    } catch (const tf2::TransformException &) {
      return;
    }
  }
  pcl::PointCloud<PointType> cloud;
  pcl::fromROSMsg(msg, cloud);
  front_obstacle::GroundSamples ground_samples;
  for (const auto & point : cloud) {
    const auto p = to_vehicle * tf2::Vector3(point.x, point.y, point.z);
    front_obstacle::addGroundSample(ground_samples, {
      static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())}, local_ground_z_);
  }
  front_ground_.emplace_back(rclcpp::Time(msg.header.stamp), front_obstacle::estimateGround(ground_samples));
  if (front_ground_.size() > 3) front_ground_.pop_front();
}

std::vector<grid_map::Index> BuildCostMap::FindFrontObstacleCells(
    const pcl::PointCloud<PointType> & cloud, const rclcpp::Time & stamp)
{
  // PCL can round the processed cloud's stamp to microseconds.
  const auto ground = std::find_if(front_ground_.rbegin(), front_ground_.rend(),
      [&](const auto & scan) { return std::abs((stamp - scan.first).nanoseconds()) <= 2000; });
  const bool use_processed_ground = ground == front_ground_.rend();
  front_obstacle::GroundSamples ground_samples;
  std::vector<front_obstacle::Return> returns;
  for (const auto & p : cloud) {
    if (p.x >= front_obstacle::front_min_x && p.x <= front_obstacle::front_max_x &&
        std::abs(p.y) <= front_obstacle::front_half_width) returns.push_back({p.x,p.y,p.z});
    if (use_processed_ground) {
      front_obstacle::addGroundSample(ground_samples, {p.x, p.y, p.z}, local_ground_z_);
    }
  }
  const auto profile = use_processed_ground ? front_obstacle::estimateGround(ground_samples) : ground->second;
  std::vector<grid_map::Index> cells;
  for (const auto & p : front_obstacle::detectSupported(profile, returns)) {
    grid_map::Index index;
    if (local_map_.getIndex(grid_map::Position(p.x, p.y), index)) {
      cells.push_back(index);
    }
  }
  return cells;
}

bool BuildCostMap::transformCloudToFrame(
    const pcl::PointCloud<PointType>::Ptr & cloud,
    const std::string & source_frame, const std::string & target_frame,
    pcl::PointCloud<PointType> & transformed)
{
    transformed.clear();
    std::string source = source_frame;
    if (!source.empty() && source.front() == '/') source.erase(0, 1);
    if (source.empty()) return false;
    geometry_msgs::msg::TransformStamped tfs;
    if (source != target_frame)
    {
        try { tfs = buffer_.lookupTransform(target_frame, source, rclcpp::Time(0)); }
        catch (const tf2::TransformException & e)
        {
            RCLCPP_WARN(node_->get_logger(), "Navigation map TF failed: %s", e.what());
            return false;
        }
    }
    for (const auto & p : cloud->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        PointType point = p;
        if (source != target_frame)
        {
            geometry_msgs::msg::PointStamped in, out;
            in.point.x = p.x; in.point.y = p.y; in.point.z = p.z;
            tf2::doTransform(in, out, tfs);
            point.x = out.point.x; point.y = out.point.y; point.z = out.point.z;
        }
        if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z))
            transformed.push_back(point);
    }
    return cloud->empty() || !transformed.empty();
}

