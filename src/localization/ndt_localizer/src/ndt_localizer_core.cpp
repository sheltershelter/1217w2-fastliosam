// 简介：NDT是一种基于正态分布变换的点云配准算法，它可以用于在已知的点云地图中进行激光雷达的定位
// 修订：2023.12.08 - - - - 适配徐工XUV25B

#include "ndt_localizer/ndt_localizer_core.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <yaml-cpp/yaml.h>

#include <pcl/common/transforms.h>
#include <pcl/common/common.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/utils.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace
{
constexpr double kMaxMotionSpeed = 2.5;
constexpr double kMaxMotionHorizon = 1.0;
constexpr double kMaxYawRate = 1.0;
constexpr double kPositionSlack = 0.35;
constexpr double kYawSlack = 0.20;
constexpr double kHeightSlack = 0.7;
constexpr double kRecoveryAnchorMaxAge = 3.0;
constexpr double kRecoveryOdomMaxSampleGap = 0.15;
constexpr double kCloseScanRange = 18.0;
constexpr std::size_t kMinCloseScanPoints = 500;
constexpr double kCloseScanPositionTolerance = 0.50;
constexpr double kCloseScanYawTolerance = 0.20;
constexpr double kEarthRadius = 6371000.0;
constexpr double kRadians = 3.141592653589793 / 180.0;
constexpr double kInsGuessMaxAge = 1.0;
constexpr double kInsGuessPairGap = 0.20;
constexpr double kInsGuessLifetime = 1.5;

class HorizontalPointRepresentation : public pcl::PointRepresentation<pcl::PointXYZ>
{
public:
  HorizontalPointRepresentation() {nr_dimensions_ = 2;}

  void copyToFloatArray(const pcl::PointXYZ & point, float * coordinates) const override
  {
    coordinates[0] = point.x;
    coordinates[1] = point.y;
  }
};

double horizontal_limit(double elapsed)
{
  return kPositionSlack + kMaxMotionSpeed * std::min(elapsed, kMaxMotionHorizon);
}

double yaw(const Eigen::Matrix4f & pose)
{
  return std::atan2(pose(1, 0), pose(0, 0));
}

void setIdentityTransform(
  geometry_msgs::msg::TransformStamped & transform,
  const std::string & parent_frame,
  const std::string & child_frame,
  const rclcpp::Time & stamp)
{
  transform.header.stamp = stamp;
  transform.header.frame_id = parent_frame;
  transform.child_frame_id = child_frame;
  transform.transform.translation.x = 0.0;
  transform.transform.translation.y = 0.0;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation.x = 0.0;
  transform.transform.rotation.y = 0.0;
  transform.transform.rotation.z = 0.0;
  transform.transform.rotation.w = 1.0;
}
}  // namespace

NdtLocalizer::NdtLocalizer(const rclcpp::Node::SharedPtr & node)
: node_(node),
  tf2_buffer_(node_->get_clock()),
  tf2_listener_(std::make_unique<tf2_ros::TransformListener>(tf2_buffer_, node_)),
  tf2_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(node_)),
  map_points_ptr_(std::make_shared<pcl::PointCloud<pcl::PointXYZ>>())
{
  key_value_stdmap_["state"] = "Initializing";
  init_params();

  ndt_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    ndt_pose_topic_, rclcpp::QoS(10));

  initial_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    rviz_pose_topic_, rclcpp::QoS(10),
    std::bind(&NdtLocalizer::callback_init_pose, this, std::placeholders::_1));

  map_points_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    map_points_topic_, rclcpp::QoS(1).transient_local().reliable(),
    std::bind(&NdtLocalizer::callback_pointsmap, this, std::placeholders::_1));

  sensor_points_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    current_points_topic_, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&NdtLocalizer::callback_pointcurrent, this, std::placeholders::_1));

  if (use_gnss_) {
    gnss_sub_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
      gnss_topic_, rclcpp::SensorDataQoS(),
      std::bind(&NdtLocalizer::callback_gnss, this, std::placeholders::_1));
    recovery_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom_by_imu_gnss", rclcpp::SensorDataQoS(),
      std::bind(&NdtLocalizer::callback_recovery_odom, this, std::placeholders::_1));
    if (ins_guess_cal_ready_) {
      ins_guess_height_index_.setPointRepresentation(
        std::make_shared<HorizontalPointRepresentation>());
      ins_guess_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        ins_guess_topic_, rclcpp::QoS(10));
      ins_guess_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(500), [this]() {update_ins_guess(true);});
    }
  }

}

void NdtLocalizer::init_params()
{
  rviz_pose_topic_ = node_->declare_parameter<std::string>("rviz_pose_topic", "/initialpose");
  current_points_topic_ =
    node_->declare_parameter<std::string>("current_points_topic", "/all_lidars_preprocessed_ros");
  map_points_topic_ =
    node_->declare_parameter<std::string>("map_points_topic", "/global_laser_cloud_map");
  gnss_topic_ = node_->declare_parameter<std::string>("gnss_topic", "/gnss");
  map_file_ = node_->declare_parameter<std::string>("map_file", "");
  initial_heading_target_file_ = node_->declare_parameter<std::string>(
    "initial_heading_target_file", "");
  ins_guess_topic_ = node_->declare_parameter<std::string>(
    "ins_pose_guess_marker_topic", "/ndt_out/ins_pose_guess_marker");
  ndt_pose_topic_ = node_->declare_parameter<std::string>("ndt_pose_topic", "/ndt_out/ndt_pose");
  use_gnss_ = node_->declare_parameter<bool>("use_gnss", true);
  if (use_gnss_) {
    const bool require_gnss_metadata = !initial_heading_target_file_.empty();
    auto handle_missing_gnss_metadata = [&](const std::string & reason) {
      if (require_gnss_metadata) {
        throw std::runtime_error(reason);
      }
      RCLCPP_WARN(
        node_->get_logger(),
        "%s; disabling GNSS assistance and waiting for RViz 2D Pose Estimate (%s).",
        reason.c_str(), rviz_pose_topic_.c_str());
      use_gnss_ = false;
    };

    if (map_file_.empty()) {
      handle_missing_gnss_metadata("GNSS localization requires an explicit map_file");
    } else {
      const auto slash = map_file_.find_last_of('/');
      const std::string directory = slash == std::string::npos ? "." : map_file_.substr(0, slash);
      const std::string basename = slash == std::string::npos ? map_file_ : map_file_.substr(slash + 1);
      YAML::Node metadata;
      bool loaded_metadata = false;
      try {
        metadata = YAML::LoadFile(directory + "/config.yaml");
        loaded_metadata = true;
      } catch (const std::exception & ex) {
        handle_missing_gnss_metadata(
          std::string("Cannot load GNSS map metadata ") + directory + "/config.yaml: " + ex.what());
      }

      if (loaded_metadata) {
        YAML::Node entry;
        try {
          if (!metadata.IsSequence()) {
            throw std::runtime_error("Map metadata is not a sequence");
          }
          for (const auto & candidate : metadata) {
            if (candidate.IsMap() && candidate["name"] &&
              candidate["name"].as<std::string>() == basename)
            {
              entry.reset(candidate);
              break;
            }
          }
          if (!entry.IsMap()) {
            throw std::runtime_error("No GPS origin metadata for map: " + basename);
          }
          map_latitude_ = entry["latitude"].as<double>();
          map_longitude_ = entry["longitude"].as<double>();
          map_altitude_ = entry["altitude"].as<double>();
          if (!std::isfinite(map_latitude_) || std::abs(map_latitude_) > 90.0 ||
            !std::isfinite(map_longitude_) || std::abs(map_longitude_) > 180.0 ||
            !std::isfinite(map_altitude_))
          {
            throw std::runtime_error("Invalid GPS map origin for " + basename);
          }
        } catch (const std::exception & ex) {
          handle_missing_gnss_metadata(ex.what());
        }
        if (use_gnss_) {
          try {
            load_ins_guess_calibration(entry);
          } catch (const std::exception & ex) {
            if (require_gnss_metadata) {
              throw;
            }
            RCLCPP_WARN(node_->get_logger(), "INS reference arrow unavailable: %s", ex.what());
          }
          if (require_gnss_metadata) {
            gps_to_map_yaw_ = ins_guess_cal_.yaw;
            gps_to_map_x_ = ins_guess_cal_.x;
            gps_to_map_y_ = ins_guess_cal_.y;
            gps_alignment_ready_ = true;
            gps_alignment_from_config_ = true;
          }
          RCLCPP_INFO(node_->get_logger(), "Map GPS origin: %.9f, %.9f", map_latitude_, map_longitude_);
        }
      }
    }
  }
  if (!initial_heading_target_file_.empty()) {
    if (!use_gnss_) {
      throw std::runtime_error("initial_heading_target_file requires use_gnss=true");
    }
    std::ifstream target_file(initial_heading_target_file_);
    if (!target_file) {
      throw std::runtime_error("Cannot open initial heading GPS file: " + initial_heading_target_file_);
    }
    std::string line;
    bool found = false;
    while (std::getline(target_file, line)) {
      const auto comment = line.find('#');
      if (comment != std::string::npos) line.erase(comment);
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream values(line);
      double latitude = 0.0, longitude = 0.0;
      if (!(values >> latitude)) continue;
      if (!(values >> longitude)) {
        throw std::runtime_error("GPS target file must contain latitude and longitude on one data line");
      }
      std::string extra;
      if (values >> extra || found || !std::isfinite(latitude) || !std::isfinite(longitude) ||
          std::abs(latitude) > 90.0 || std::abs(longitude) > 180.0) {
        throw std::runtime_error("GPS target file must contain exactly one valid 'latitude longitude' pair");
      }
      target_latitude_ = latitude;
      target_longitude_ = longitude;
      found = true;
    }
    if (!found) {
      throw std::runtime_error("GPS target file contains no latitude/longitude pair");
    }
    has_heading_target_ = true;
    RCLCPP_INFO(node_->get_logger(), "Initial heading target GPS: %.9f, %.9f",
      target_latitude_, target_longitude_);
    RCLCPP_INFO(node_->get_logger(),
      "GNSS-to-map rotation calibrated from saved GNSS/map waypoints: yaw=%.2f deg",
      gps_to_map_yaw_ * 180.0 / 3.141592653589793);
  }
  veh_frame_ = node_->declare_parameter<std::string>("veh_frame", veh_frame_);
  map_frame_ = node_->declare_parameter<std::string>("map_frame", map_frame_);

  const double trans_epsilon =
    node_->declare_parameter<double>("trans_epsilon", ndt_.getTransformationEpsilon());
  const double step_size = node_->declare_parameter<double>("step_size", ndt_.getStepSize());
  const double resolution = node_->declare_parameter<double>("resolution", ndt_.getResolution());
  const int max_iterations =
    node_->declare_parameter<int>("max_iterations", ndt_.getMaximumIterations());
  converged_param_transform_probability_ = node_->declare_parameter<double>(
    "converged_param_transform_probability",
    converged_param_transform_probability_);
  max_measurement_range_ =
    node_->declare_parameter<double>("max_measurement_range", max_measurement_range_);
  voxel_leaf_size_ = node_->declare_parameter<double>("voxel_leaf_size", voxel_leaf_size_);
  map_voxel_leaf_size_ = node_->declare_parameter<double>(
    "map_voxel_leaf_size", map_voxel_leaf_size_);

  ndt_.setTransformationEpsilon(trans_epsilon);
  ndt_.setStepSize(step_size);
  ndt_.setResolution(resolution);
  ndt_.setMaximumIterations(max_iterations);

  RCLCPP_INFO(
    node_->get_logger(),
    "trans_epsilon: %lf, step_size: %lf, resolution: %lf, max_iterations: %d",
    trans_epsilon, step_size, resolution, max_iterations);
}

void NdtLocalizer::load_ins_guess_calibration(const YAML::Node & entry)
{
  const bool has_calibration_quality = static_cast<bool>(entry["calibration_valid"]);
  if (has_calibration_quality && !entry["calibration_valid"].as<bool>()) {
    throw std::runtime_error("Map metadata marks GNSS calibration invalid");
  }
  const auto points = entry["gnss_points"];
  if (!points || !points.IsSequence() || points.size() < (has_calibration_quality ? 2U : 5U)) {
    throw std::runtime_error("GPS calibration has too few GNSS/map waypoint pairs");
  }

  const double north_scale = kRadians * kEarthRadius;
  const double east_scale = north_scale * std::cos(map_latitude_ * kRadians);
  std::vector<Eigen::Vector2d> enu_points, map_points;
  Eigen::Vector2d enu_center = Eigen::Vector2d::Zero();
  Eigen::Vector2d map_center = Eigen::Vector2d::Zero();
  for (const auto & point : points) {
    const double latitude = point["latitude"].as<double>();
    const double longitude = point["longitude"].as<double>();
    Eigen::Vector2d enu((longitude - map_longitude_) * east_scale,
      (latitude - map_latitude_) * north_scale);
    Eigen::Vector2d map(point["map_x"].as<double>(), point["map_y"].as<double>());
    if (!enu.allFinite() || std::abs(latitude) > 90.0 || std::abs(longitude) > 180.0 ||
      !map.allFinite())
    {
      throw std::runtime_error("Non-finite or out-of-range GNSS/map waypoint");
    }
    enu_center += enu;
    map_center += map;
    enu_points.push_back(enu);
    map_points.push_back(map);
  }
  if (has_calibration_quality) {
    enu_center /= points.size();
    map_center /= points.size();
  } else {
    // Historical maps used the stored first waypoint as the map origin.
    enu_center.setZero();
    map_center = map_points.front();
  }
  double dot_sum = 0.0, cross_sum = 0.0;
  for (std::size_t i = has_calibration_quality ? 0 : 1; i < points.size(); ++i) {
    const Eigen::Vector2d enu = enu_points[i] - enu_center;
    const Eigen::Vector2d map = map_points[i] - map_center;
    dot_sum += enu.dot(map);
    cross_sum += enu.x() * map.y() - enu.y() * map.x();
  }
  if (!std::isfinite(dot_sum) || !std::isfinite(cross_sum) ||
    std::hypot(dot_sum, cross_sum) < (has_calibration_quality ? 10.0 : 1.0))
  {
    throw std::runtime_error("Saved GNSS/map waypoints do not define a reliable transform");
  }
  const double angle = std::atan2(cross_sum, dot_sum);
  const Eigen::Rotation2Dd rotation(angle);
  const Eigen::Vector2d origin = map_center - rotation * enu_center;
  double baseline = 0.0;
  double squared_error = 0.0;
  for (std::size_t i = 0; i < map_points.size(); ++i) {
    squared_error += (rotation * enu_points[i] + origin - map_points[i]).squaredNorm();
    for (std::size_t j = 0; j < i; ++j) {
      baseline = std::max(baseline, (map_points[i] - map_points[j]).norm());
    }
  }
  ins_guess_cal_ = {angle, origin.x(), origin.y(), baseline,
    std::sqrt(squared_error / map_points.size())};
  ins_guess_cal_ready_ = true;
  RCLCPP_INFO(node_->get_logger(),
    "INS reference calibration: yaw=%.2f deg, baseline=%.2f m, RMSE=%.3f m",
    angle / kRadians, baseline, ins_guess_cal_.rmse);
}

void NdtLocalizer::removePointsByRange(
  const pcl::PointCloud<pcl::PointXYZ> & in_pcl,
  pcl::PointCloud<pcl::PointXYZ> & out_pcl,
  double min_range, double max_range)
{
  if (min_range >= max_range) {
    RCLCPP_ERROR_ONCE(
      node_->get_logger(), "min_range>=max_range @(%lf, %lf)", min_range, max_range);
    return;
  }

  const double square_min_range = min_range * min_range;
  const double square_max_range = max_range * max_range;

  out_pcl.points.clear();
  out_pcl.header = in_pcl.header;
  out_pcl.is_dense = in_pcl.is_dense;
  out_pcl.height = 1;
  out_pcl.points.reserve(in_pcl.points.size());

  for (const auto & p : in_pcl.points) {
    const double square_distance = p.x * p.x + p.y * p.y;
    if (square_min_range <= square_distance && square_distance <= square_max_range) {
      out_pcl.points.push_back(p);
    }
  }

  out_pcl.width = static_cast<std::uint32_t>(out_pcl.points.size());
}

void NdtLocalizer::downsampler(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & in,
  pcl::PointCloud<pcl::PointXYZ>::Ptr & out, double max_range)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr in_pcl_ptr(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*in, *in_pcl_ptr);

  pcl::PointCloud<pcl::PointXYZ>::Ptr range_filtered_ptr(
    new pcl::PointCloud<pcl::PointXYZ>());
  removePointsByRange(*in_pcl_ptr, *range_filtered_ptr, 0.0, max_range);

  if (voxel_leaf_size_ >= 0.1) {
    pcl::VoxelGrid<pcl::PointXYZ> voxel_grid_filter;
    voxel_grid_filter.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
    voxel_grid_filter.setInputCloud(range_filtered_ptr);

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_in_pcl_ptr(
      new pcl::PointCloud<pcl::PointXYZ>());
    voxel_grid_filter.filter(*filtered_in_pcl_ptr);
    out = filtered_in_pcl_ptr;
  } else {
    out = range_filtered_ptr;
  }
}

void NdtLocalizer::callback_init_pose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose_conv_msg_ptr)
{
  RCLCPP_INFO(node_->get_logger(), "[0] initPoseCallback Now.");

  const auto & raw_p = pose_conv_msg_ptr->pose.pose.position;
  const auto & raw_q = pose_conv_msg_ptr->pose.pose.orientation;
  const double q_norm = std::sqrt(
    raw_q.x * raw_q.x + raw_q.y * raw_q.y + raw_q.z * raw_q.z + raw_q.w * raw_q.w);
  if (!std::isfinite(raw_p.x) || !std::isfinite(raw_p.y) || !std::isfinite(raw_p.z) ||
    !std::isfinite(q_norm) || q_norm < 1e-6)
  {
    RCLCPP_WARN(node_->get_logger(), "Ignored invalid initial pose (non-finite or zero quaternion).");
    return;
  }

  geometry_msgs::msg::PoseWithCovarianceStamped normalized_pose = *pose_conv_msg_ptr;
  normalized_pose.pose.pose.orientation.x /= q_norm;
  normalized_pose.pose.pose.orientation.y /= q_norm;
  normalized_pose.pose.pose.orientation.z /= q_norm;
  normalized_pose.pose.pose.orientation.w /= q_norm;

  std::string frame_id = remove_first_slash(normalized_pose.header.frame_id);
  if (frame_id.empty()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Initial pose has empty frame_id; assuming [%s] frame.", map_frame_.c_str());
    frame_id = map_frame_;
    normalized_pose.header.frame_id = map_frame_;
  } else if (frame_id != map_frame_) {
    RCLCPP_INFO(node_->get_logger(), "NDT suggest you pub init pose in [map] frame by Rviz.");
  }

  geometry_msgs::msg::PoseWithCovarianceStamped map_pose;
  if (frame_id == map_frame_) {
    map_pose = normalized_pose;
  } else {
    auto tf_pose_to_map_ptr = std::make_shared<geometry_msgs::msg::TransformStamped>();
    if (!get_transform(map_frame_, normalized_pose.header.frame_id, tf_pose_to_map_ptr)) {
      return;
    }

    tf2::doTransform(normalized_pose, map_pose, *tf_pose_to_map_ptr);
  }
  map_pose.header.frame_id = map_frame_;

  std::lock_guard<std::mutex> lock(ndt_map_mtx_);
  initial_pose_cov_msg_ = map_pose;
  if (map_points_ptr_ && !map_points_ptr_->empty()) {
    pcl::PointXYZ origin_guess_point;
    origin_guess_point.x = initial_pose_cov_msg_.pose.pose.position.x;
    origin_guess_point.y = initial_pose_cov_msg_.pose.pose.position.y;
    origin_guess_point.z = initial_pose_cov_msg_.pose.pose.position.z;
    const pcl::PointXYZ nearest_guass_point =
      findClosestPointInMap(map_points_ptr_, origin_guess_point);
    initial_pose_cov_msg_.pose.pose.position.z = nearest_guass_point.z;
    initial_pose_needs_map_z_ = false;
  } else {
    initial_pose_needs_map_z_ = true;
  }

  manual_pose_received_ = true;
  gps_anchor_set_ = false;
  if (!gps_alignment_from_config_) {
    gps_alignment_ready_ = false;
  }
  has_good_ndt_pose_ = false;
  have_gnss_recovery_anchor_ = false;
  have_recovery_odom_anchor_ = false;
  using_close_range_ = false;
  rejected_scans_ = 0;
  last_gnss_retry_sec_ = 0.0;
  delta_trans_.setIdentity();

  const double init_yaw_deg =
    tf2::getYaw(initial_pose_cov_msg_.pose.pose.orientation) * 180.0 / M_PI;
  RCLCPP_INFO(
    node_->get_logger(),
    "Received RViz initial pose: map=(%.3f, %.3f, %.3f), yaw=%.2f deg%s",
    initial_pose_cov_msg_.pose.pose.position.x,
    initial_pose_cov_msg_.pose.pose.position.y,
    initial_pose_cov_msg_.pose.pose.position.z,
    init_yaw_deg,
    initial_pose_needs_map_z_ ? " (height pending map load)" : "");
}

void NdtLocalizer::callback_pointsmap(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr map_points_msg_ptr)
{
  RCLCPP_INFO_ONCE(node_->get_logger(), "[2] pointsMapCallback Now.");

  pcl::PointCloud<pcl::PointXYZ>::Ptr loaded_map(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*map_points_msg_ptr, *loaded_map);
  if (map_voxel_leaf_size_ >= 0.1) {
    pcl::VoxelGrid<pcl::PointXYZ> filter;
    filter.setLeafSize(
      map_voxel_leaf_size_, map_voxel_leaf_size_, map_voxel_leaf_size_);
    filter.setInputCloud(loaded_map);
    pcl::PointCloud<pcl::PointXYZ>::Ptr reduced(new pcl::PointCloud<pcl::PointXYZ>);
    filter.filter(*reduced);
    RCLCPP_INFO(node_->get_logger(), "NDT map downsampled from %zu to %zu points",
      loaded_map->size(), reduced->size());
    loaded_map = reduced;
  }

  const auto trans_epsilon = ndt_.getTransformationEpsilon();
  const auto step_size = ndt_.getStepSize();
  const auto resolution = ndt_.getResolution();
  const auto max_iterations = ndt_.getMaximumIterations();

  pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt_new;
  ndt_new.setTransformationEpsilon(trans_epsilon);
  ndt_new.setStepSize(step_size);
  ndt_new.setResolution(resolution);
  ndt_new.setMaximumIterations(max_iterations);
  ndt_new.setInputTarget(loaded_map);

  std::lock_guard<std::mutex> lock(ndt_map_mtx_);
  map_points_ptr_ = loaded_map;
  ndt_ = ndt_new;
  if (ins_guess_pub_ && !loaded_map->empty()) {
    pcl::getMinMax3D(*loaded_map, ins_guess_map_min_, ins_guess_map_max_);
    ins_guess_height_index_.setInputCloud(loaded_map);
  }
  if (manual_pose_received_ && !has_good_ndt_pose_ && initial_pose_needs_map_z_ &&
    !map_points_ptr_->empty())
  {
    pcl::PointXYZ origin_guess_point;
    origin_guess_point.x = initial_pose_cov_msg_.pose.pose.position.x;
    origin_guess_point.y = initial_pose_cov_msg_.pose.pose.position.y;
    origin_guess_point.z = initial_pose_cov_msg_.pose.pose.position.z;
    initial_pose_cov_msg_.pose.pose.position.z =
      findClosestPointInMap(map_points_ptr_, origin_guess_point).z;
    initial_pose_needs_map_z_ = false;
    RCLCPP_INFO(
      node_->get_logger(),
      "Updated RViz initial pose height from loaded map: map=(%.3f, %.3f, %.3f)",
      initial_pose_cov_msg_.pose.pose.position.x,
      initial_pose_cov_msg_.pose.pose.position.y,
      initial_pose_cov_msg_.pose.pose.position.z);
  }
  try_initialize_from_gnss();
}

void NdtLocalizer::callback_pointcurrent(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr sensor_points_sensorTF_msg_ptr)
{
  RCLCPP_INFO(node_->get_logger(), "[3] pointsCurrentCallback Now.");
  const auto exe_start_time = std::chrono::system_clock::now();

  std::lock_guard<std::mutex> lock(ndt_map_mtx_);

  const std::string sensor_frame = sensor_points_sensorTF_msg_ptr->header.frame_id;
  const auto sensor_ros_time = sensor_points_sensorTF_msg_ptr->header.stamp;
  if (sensor_ros_time.sec < 0 || sensor_ros_time.nanosec >= 1000000000) {
    return;
  }
  const double scan_stamp_sec = rclcpp::Time(sensor_ros_time).seconds();
  if (has_good_ndt_pose_ && scan_stamp_sec <= last_good_scan_sec_) {
    return;
  }
  Eigen::Matrix4f odom_prior = Eigen::Matrix4f::Identity();
  const bool has_odom_prior = has_good_ndt_pose_ && recovery_odom_prior(scan_stamp_sec, odom_prior);
  // Keep one alignment per scan. After rejection, try the other range; retain
  // the range of the last accepted scan while it still agrees with odometry.
  bool close_range = has_odom_prior && max_measurement_range_ > kCloseScanRange &&
    (using_close_range_ != (rejected_scans_ % 2 != 0));
  pcl::PointCloud<pcl::PointXYZ>::Ptr sensor_points_sensorTF_ptr(
    new pcl::PointCloud<pcl::PointXYZ>());
  downsampler(sensor_points_sensorTF_msg_ptr, sensor_points_sensorTF_ptr,
    close_range ? kCloseScanRange : max_measurement_range_);
  if (close_range && sensor_points_sensorTF_ptr->size() < kMinCloseScanPoints) {
    close_range = false;
    downsampler(sensor_points_sensorTF_msg_ptr, sensor_points_sensorTF_ptr, max_measurement_range_);
  }

  auto TF_veh_to_sensor_ptr = std::make_shared<geometry_msgs::msg::TransformStamped>();
  if (sensor_points_sensorTF_ptr->empty() ||
    !get_transform(veh_frame_, sensor_frame, TF_veh_to_sensor_ptr))
  {
    return;
  }

  const Eigen::Affine3d veh_to_sensor_affine = tf2::transformToEigen(*TF_veh_to_sensor_ptr);
  const Eigen::Matrix4f veh_to_sensor_matrix = veh_to_sensor_affine.matrix().cast<float>();

  pcl::PointCloud<pcl::PointXYZ>::Ptr sensor_points_vehTF_ptr(
    new pcl::PointCloud<pcl::PointXYZ>);
  pcl::transformPointCloud(
    *sensor_points_sensorTF_ptr, *sensor_points_vehTF_ptr, veh_to_sensor_matrix);

  std::cout << "MapPoints:" << map_points_ptr_->size()
            << "NowPoints:" << sensor_points_vehTF_ptr->size() << std::endl;

  ndt_.setInputSource(sensor_points_vehTF_ptr);

  if (ndt_.getInputTarget() == nullptr) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "NDT's Target Points is NULL!");
    return;
  }
  if (!manual_pose_received_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
      "Waiting for RViz 2D Pose Estimate (%s) or GNSS target-file initialization.",
      rviz_pose_topic_.c_str());
    return;
  }

  Eigen::Matrix4f initial_pose_matrix = Eigen::Matrix4f::Identity();
  if (!has_good_ndt_pose_) {
    Eigen::Affine3d initial_pose_affine;
    tf2::fromMsg(initial_pose_cov_msg_.pose.pose, initial_pose_affine);
    initial_pose_matrix = initial_pose_affine.matrix().cast<float>();
  } else {
    initial_pose_matrix = last_good_trans_ * delta_trans_;
    if (close_range) {
      initial_pose_matrix = odom_prior;
    } else {
      try_gnss_recovery_seed(scan_stamp_sec, initial_pose_matrix);
    }
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr output_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  const auto align_start_time = std::chrono::system_clock::now();
  key_value_stdmap_["state"] = "Aligning";

  ndt_.align(*output_cloud, initial_pose_matrix);

  Eigen::Matrix4f result_pose_matrix = ndt_.getFinalTransformation();
  double score = ndt_.getTransformationProbability();
  int iteration_num = ndt_.getFinalNumIteration();

  // Manual click-and-drag guesses in RViz can be 1-3 m or 10-20 deg off and
  // exhaust a single max_iterations pass while still converging cleanly.
  if (!has_good_ndt_pose_ && iteration_num >= ndt_.getMaximumIterations() &&
    result_pose_matrix.allFinite())
  {
    const Eigen::Vector2f init_shift =
      result_pose_matrix.block<2, 1>(0, 3) - initial_pose_matrix.block<2, 1>(0, 3);
    const double init_yaw_shift =
      std::abs(std::remainder(yaw(result_pose_matrix) - yaw(initial_pose_matrix), 2.0 * M_PI));
    if (init_shift.norm() <= 5.0f && init_yaw_shift <= M_PI / 4.0) {
      ndt_.align(*output_cloud, result_pose_matrix);
      result_pose_matrix = ndt_.getFinalTransformation();
      score = ndt_.getTransformationProbability();
      iteration_num = ndt_.getFinalNumIteration();
    }
  }

  key_value_stdmap_["state"] = "Sleeping";
  const auto align_end_time = std::chrono::system_clock::now();
  const double align_time =
    std::chrono::duration_cast<std::chrono::microseconds>(align_end_time - align_start_time).count() /
    1000.0;

  const bool registration_valid = ndt_.hasConverged() && result_pose_matrix.allFinite() &&
    std::isfinite(score) && score >= converged_param_transform_probability_ &&
    iteration_num < ndt_.getMaximumIterations();
  const double elapsed = scan_stamp_sec - last_good_scan_sec_;
  const Eigen::Matrix4f & reference_trans =
    has_good_ndt_pose_ ? last_good_trans_ : initial_pose_matrix;
  const Eigen::Vector3f displacement =
    result_pose_matrix.block<3, 1>(0, 3) - reference_trans.block<3, 1>(0, 3);
  const double heading_change =
    std::abs(std::remainder(yaw(result_pose_matrix) - yaw(reference_trans), 2.0 * M_PI));
  const bool motion_valid = !has_good_ndt_pose_ ||
    (displacement.head<2>().norm() <= horizontal_limit(elapsed) &&
    std::abs(displacement.z()) <= kHeightSlack &&
    heading_change <= kYawSlack + kMaxYawRate * std::min(elapsed, kMaxMotionHorizon));
  const bool close_range_consistent = !close_range ||
    ((result_pose_matrix.block<2, 1>(0, 3) - odom_prior.block<2, 1>(0, 3)).norm() <=
      kCloseScanPositionTolerance &&
    std::abs(std::remainder(yaw(result_pose_matrix) - yaw(odom_prior), 2.0 * M_PI)) <=
      kCloseScanYawTolerance);

  if (!registration_valid || !motion_valid || !close_range_consistent) {
    ++rejected_scans_;
    delta_trans_.setIdentity();
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 500,
      "NDT rejected scan: %s (score %.2f, iterations %d, XY step %.2f m, yaw step %.2f rad)",
      !registration_valid ? "registration quality" :
      !motion_valid ? "motion outside continuity limits" : "close-range result disagrees with odometry",
      score, iteration_num, displacement.head<2>().norm(), heading_change);
    return;
  }

  Eigen::Affine3d result_pose_affine;
  result_pose_affine.matrix() = result_pose_matrix.cast<double>();
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = sensor_ros_time;
  pose.header.frame_id = map_frame_;
  pose.pose = tf2::toMsg(result_pose_affine);

  geometry_msgs::msg::TransformStamped transform;
  try {
    const auto odom_pose = tf2_buffer_.transform(pose, "odom");
    transform.header.stamp = sensor_ros_time;
    transform.header.frame_id = "odom";
    transform.child_frame_id = veh_frame_;
    transform.transform.translation.x = odom_pose.pose.position.x;
    transform.transform.translation.y = odom_pose.pose.position.y;
    transform.transform.translation.z = odom_pose.pose.position.z;
    transform.transform.rotation = odom_pose.pose.orientation;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "%s", ex.what());
    return;
  }

  if (has_good_ndt_pose_ && rejected_scans_ == 0 && elapsed <= 0.25) {
    delta_trans_ = last_good_trans_.inverse() * result_pose_matrix;
  } else {
    delta_trans_.setIdentity();
  }
  last_good_trans_ = result_pose_matrix;
  last_good_scan_sec_ = scan_stamp_sec;
  has_good_ndt_pose_ = true;
  rejected_scans_ = 0;
  last_gnss_retry_sec_ = 0.0;
  if (close_range && !using_close_range_) {
    RCLCPP_INFO(node_->get_logger(), "NDT recovered using close-range points and INS odometry");
  }
  using_close_range_ = close_range;
  // Keep the full-range anchor fixed during close-range tracking to bound
  // drift against an independent source instead of validating each step alone.
  if (!close_range) {
    have_recovery_odom_anchor_ = recovery_odom_at(scan_stamp_sec, recovery_odom_anchor_);
    recovery_odom_anchor_pose_ = result_pose_matrix;
  }

  GnssSample matched{};
  if (use_gnss_ && gnss_at(scan_stamp_sec, matched)) {
    const double map_x = pose.pose.position.x;
    const double map_y = pose.pose.position.y;
    gnss_recovery_anchor_ = matched;
    gnss_recovery_anchor_xy_ = Eigen::Vector2d(map_x, map_y);
    have_gnss_recovery_anchor_ = true;

    if (!gps_anchor_set_) {
      anchor_gps_east_ = matched.east;
      anchor_gps_north_ = matched.north;
      anchor_map_x_ = map_x;
      anchor_map_y_ = map_y;
      gps_anchor_set_ = true;
    } else if (!gps_alignment_ready_) {
      const double ge = matched.east - anchor_gps_east_;
      const double gn = matched.north - anchor_gps_north_;
      const double mx = map_x - anchor_map_x_;
      const double my = map_y - anchor_map_y_;
      if (std::hypot(ge, gn) >= 5.0 && std::hypot(mx, my) >= 5.0) {
        gps_to_map_yaw_ = std::atan2(my, mx) - std::atan2(gn, ge);
        gps_alignment_ready_ = true;
        RCLCPP_INFO(node_->get_logger(), "GPS-to-map calibrated from NDT motion; yaw=%.2f deg",
          gps_to_map_yaw_ * 180.0 / M_PI);
      }
    }
  }
  ndt_pose_pub_->publish(pose);
  tf2_broadcaster_->sendTransform(transform);

  const auto finished = std::chrono::system_clock::now();
  RCLCPP_DEBUG(node_->get_logger(), "NDT accepted: score %.2f, iterations %d, align %.1f ms, total %.1f ms",
    score, iteration_num,
    std::chrono::duration<double, std::milli>(align_end_time - align_start_time).count(),
    std::chrono::duration<double, std::milli>(finished - exe_start_time).count());
}

void NdtLocalizer::callback_gnss(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
{
  const auto stamp = msg->header.stamp;
  if (msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX ||
    !std::isfinite(msg->latitude) || !std::isfinite(msg->longitude) ||
    std::abs(msg->latitude) > 90.0 || std::abs(msg->longitude) > 180.0 ||
    stamp.sec < 0 || stamp.nanosec >= 1000000000)
  {
    if (ins_guess_pub_) {
      ins_guess_fix_.reset();
      hide_ins_guess("invalid GNSS fix");
    }
    return;
  }
  const double stamp_sec = rclcpp::Time(stamp).seconds();
  if (stamp_sec <= gps_stamp_sec_) {
    return;
  }

  const double ref_lat = map_latitude_ * kRadians;
  gps_east_ = (msg->longitude - map_longitude_) * kRadians *
    kEarthRadius * std::cos(ref_lat);
  gps_north_ = (msg->latitude - map_latitude_) * kRadians *
    kEarthRadius;
  gps_stamp_sec_ = stamp_sec;
  gps_available_ = true;
  gnss_history_.push_back({stamp_sec, gps_east_, gps_north_});
  if (gnss_history_.size() > 128) {
    gnss_history_.pop_front();
  }
  if (ins_guess_pub_) {
    ins_guess_fix_ = msg;
    ins_guess_fix_received_ = std::chrono::steady_clock::now();
    update_ins_guess();
  }
  try_initialize_from_gnss();
}

bool NdtLocalizer::gnss_at(double stamp, GnssSample & sample) const
{
  const auto next = std::lower_bound(gnss_history_.begin(), gnss_history_.end(), stamp,
      [](const GnssSample & fix, double time) {return fix.stamp < time;});
  if (next != gnss_history_.end() && next->stamp == stamp) {
    sample = *next;
    return true;
  }
  if (next == gnss_history_.begin() || next == gnss_history_.end()) {
    return false;
  }
  const auto & first = *std::prev(next);
  if (next->stamp - first.stamp > 0.25) {
    return false;
  }
  const double fraction = (stamp - first.stamp) / (next->stamp - first.stamp);
  sample = {stamp,
    first.east + fraction * (next->east - first.east),
    first.north + fraction * (next->north - first.north)};
  return true;
}

void NdtLocalizer::callback_recovery_odom(const nav_msgs::msg::Odometry & msg)
{
  const auto & stamp = msg.header.stamp;
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (msg.header.frame_id != "odom" || msg.child_frame_id != veh_frame_ ||
    stamp.sec < 0 || stamp.nanosec >= 1000000000 || (!stamp.sec && !stamp.nanosec) ||
    !std::isfinite(p.x) || !std::isfinite(p.y) ||
    !std::isfinite(norm) || std::abs(norm - 1.0) > 0.01)
  {
    if (ins_guess_pub_) {
      ins_guess_odom_valid_ = false;
      hide_ins_guess("invalid INS odometry");
    }
    return;
  }
  const double time = rclcpp::Time(stamp).seconds();
  if (!recovery_odom_history_.empty() && time <= recovery_odom_history_.back().stamp) {
    return;
  }
  recovery_odom_history_.push_back({time, p.x, p.y, tf2::getYaw(q)});
  if (recovery_odom_history_.size() > 128) {
    recovery_odom_history_.pop_front();
  }
  if (ins_guess_pub_) {
    ins_guess_odom_valid_ = true;
    ins_guess_odom_received_ = std::chrono::steady_clock::now();
    update_ins_guess();
  }
}

visualization_msgs::msg::Marker NdtLocalizer::ins_guess_marker_header() const
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = map_frame_;
  marker.header.stamp = node_->now();
  marker.ns = "ins_pose_guess";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::ARROW;
  marker.pose.orientation.w = 1.0;
  return marker;
}

void NdtLocalizer::hide_ins_guess(const char * reason)
{
  if (ins_guess_visible_) {
    auto marker = ins_guess_marker_header();
    marker.action = visualization_msgs::msg::Marker::DELETE;
    ins_guess_pub_->publish(marker);
    ins_guess_visible_ = false;
  }
  if (ins_guess_last_rejection_ != reason) {
    RCLCPP_WARN(node_->get_logger(), "INS reference arrow unavailable: %s", reason);
    ins_guess_last_rejection_ = reason;
  }
}

void NdtLocalizer::update_ins_guess(bool allow_older_odom)
{
  if (map_points_ptr_->empty()) {
    hide_ins_guess("waiting for map");
    return;
  }
  const auto now = node_->now().seconds();
  const auto steady_now = std::chrono::steady_clock::now();
  if (!ins_guess_fix_ || std::abs(now - gps_stamp_sec_) > kInsGuessMaxAge ||
    std::chrono::duration<double>(steady_now - ins_guess_fix_received_).count() >= kInsGuessMaxAge)
  {
    hide_ins_guess("waiting for a fresh GNSS fix");
    return;
  }
  const double altitude_difference = ins_guess_fix_->altitude - map_altitude_;
  if (!std::isfinite(altitude_difference) || std::abs(altitude_difference) > 15.0) {
    hide_ins_guess("GNSS altitude differs from map origin by more than 15 m or is invalid");
    return;
  }
  const Eigen::Vector2d xy = Eigen::Rotation2Dd(ins_guess_cal_.yaw) *
    Eigen::Vector2d(gps_east_, gps_north_) + Eigen::Vector2d(ins_guess_cal_.x, ins_guess_cal_.y);
  if (xy.x() < ins_guess_map_min_.x - 5.0 || xy.x() > ins_guess_map_max_.x + 5.0 ||
    xy.y() < ins_guess_map_min_.y - 5.0 || xy.y() > ins_guess_map_max_.y + 5.0)
  {
    hide_ins_guess("GNSS position is outside the map bounds");
    return;
  }
  if (!ins_guess_odom_valid_ ||
    std::chrono::duration<double>(steady_now - ins_guess_odom_received_).count() >= kInsGuessMaxAge)
  {
    hide_ins_guess("waiting for fresh INS odometry");
    return;
  }
  const auto & latest_odom = recovery_odom_history_.back();
  if (std::abs(now - latest_odom.stamp) > kInsGuessMaxAge ||
    std::abs(gps_stamp_sec_ - latest_odom.stamp) > kInsGuessPairGap)
  {
    hide_ins_guess("GNSS and INS odometry timestamps are out of sync");
    return;
  }
  if (gps_stamp_sec_ <= ins_guess_last_stamp_ ||
    std::chrono::duration<double>(steady_now - ins_guess_last_publish_).count() < 0.10 ||
    (!allow_older_odom && latest_odom.stamp < gps_stamp_sec_))
  {
    return;
  }
  OdomSample odom;
  if (!recovery_odom_at(gps_stamp_sec_, odom)) {
    odom = latest_odom;
  }
  std::vector<int> indices(1);
  std::vector<float> distance(1);
  if (ins_guess_height_index_.nearestKSearch(
      pcl::PointXYZ(xy.x(), xy.y(), 0.0), 1, indices, distance) != 1 ||
    !std::isfinite(map_points_ptr_->points[indices[0]].z))
  {
    hide_ins_guess("no finite map height for GNSS position");
    return;
  }
  auto marker = ins_guess_marker_header();
  marker.header.stamp = ins_guess_fix_->header.stamp;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = xy.x();
  marker.pose.position.y = xy.y();
  marker.pose.position.z = map_points_ptr_->points[indices[0]].z;
  const double heading = odom.yaw + ins_guess_cal_.yaw;
  marker.pose.orientation.z = std::sin(heading * 0.5);
  marker.pose.orientation.w = std::cos(heading * 0.5);
  marker.scale.x = 2.0;
  marker.scale.y = 0.25;
  marker.scale.z = 0.25;
  marker.color.g = 0.8F;
  marker.color.b = 1.0F;
  marker.color.a = 0.9F;
  marker.lifetime = rclcpp::Duration::from_seconds(kInsGuessLifetime);
  ins_guess_pub_->publish(marker);
  ins_guess_last_stamp_ = gps_stamp_sec_;
  ins_guess_last_publish_ = steady_now;
  ins_guess_visible_ = true;
  ins_guess_last_rejection_.clear();
}

bool NdtLocalizer::recovery_odom_at(double stamp, OdomSample & sample) const
{
  const auto next = std::lower_bound(recovery_odom_history_.begin(), recovery_odom_history_.end(),
    stamp, [](const OdomSample & odom, double time) {return odom.stamp < time;});
  if (next != recovery_odom_history_.end() && next->stamp == stamp) {
    sample = *next;
    return true;
  }
  if (next == recovery_odom_history_.begin() || next == recovery_odom_history_.end()) {
    return false;
  }
  const auto & previous = *std::prev(next);
  const double dt = next->stamp - previous.stamp;
  if (dt > kRecoveryOdomMaxSampleGap) {
    return false;
  }
  const double fraction = (stamp - previous.stamp) / dt;
  sample = {stamp,
    previous.x + fraction * (next->x - previous.x),
    previous.y + fraction * (next->y - previous.y),
    previous.yaw + fraction * std::remainder(next->yaw - previous.yaw, 2.0 * M_PI)};
  return true;
}

bool NdtLocalizer::recovery_odom_prior(double scan_stamp, Eigen::Matrix4f & seed) const
{
  const double elapsed = scan_stamp - last_good_scan_sec_;
  OdomSample current{};
  if (!have_recovery_odom_anchor_ || elapsed > kRecoveryAnchorMaxAge ||
    !recovery_odom_at(scan_stamp, current))
  {
    return false;
  }
  const auto & anchor = recovery_odom_anchor_;
  const double dx = current.x - anchor.x;
  const double dy = current.y - anchor.y;
  const double dyaw = std::remainder(current.yaw - anchor.yaw, 2.0 * M_PI);
  // Apply only relative horizontal motion. The candidate still has to pass
  // registration quality and continuity checks before it can become a pose.
  const auto & anchor_pose = recovery_odom_anchor_pose_;
  const double rotation = yaw(anchor_pose) - anchor.yaw;
  const double c = std::cos(rotation);
  const double s = std::sin(rotation);
  seed = anchor_pose;
  seed(0, 3) += c * dx - s * dy;
  seed(1, 3) += s * dx + c * dy;
  seed.block<3, 3>(0, 0) = Eigen::AngleAxisf(
    static_cast<float>(dyaw), Eigen::Vector3f::UnitZ()).toRotationMatrix() *
    anchor_pose.block<3, 3>(0, 0);
  return (seed.block<2, 1>(0, 3) - last_good_trans_.block<2, 1>(0, 3)).norm() <=
    horizontal_limit(elapsed) + kCloseScanPositionTolerance &&
    std::abs(std::remainder(yaw(seed) - yaw(last_good_trans_), 2.0 * M_PI)) <=
    kYawSlack + kMaxYawRate * std::min(elapsed, kMaxMotionHorizon);
}

void NdtLocalizer::try_gnss_recovery_seed(double scan_stamp, Eigen::Matrix4f & seed)
{
  if (rejected_scans_ < 3 || !gps_alignment_ready_ || !have_gnss_recovery_anchor_ ||
    scan_stamp - last_gnss_retry_sec_ < 1.0 ||
    scan_stamp - gnss_recovery_anchor_.stamp > kRecoveryAnchorMaxAge)
  {
    return;
  }
  GnssSample current{};
  if (!gnss_at(scan_stamp, current)) {
    return;
  }
  const double east = current.east - gnss_recovery_anchor_.east;
  const double north = current.north - gnss_recovery_anchor_.north;
  const double c = std::cos(gps_to_map_yaw_);
  const double s = std::sin(gps_to_map_yaw_);
  const Eigen::Vector2d xy = gnss_recovery_anchor_xy_ +
    Eigen::Vector2d(c * east - s * north, s * east + c * north);
  const double offset = (xy - last_good_trans_.block<2, 1>(0, 3).cast<double>()).norm();
  if (offset > horizontal_limit(scan_stamp - last_good_scan_sec_)) {
    return;
  }
  seed = last_good_trans_;
  seed.block<2, 1>(0, 3) = xy.cast<float>();
  last_gnss_retry_sec_ = scan_stamp;
  RCLCPP_INFO(node_->get_logger(), "NDT retry seeded by GNSS relative motion (%.2f m from last pose)",
    offset);
}

void NdtLocalizer::try_initialize_from_gnss()
{
  if (!has_heading_target_ || !gps_available_ || manual_pose_received_ || map_points_ptr_->empty()) {
    return;
  }

  constexpr double kEarthRadius = 6371000.0;
  constexpr double kRadians = 3.141592653589793 / 180.0;
  const double ref_lat = map_latitude_ * kRadians;
  const double target_east = (target_longitude_ - map_longitude_) * kRadians *
    kEarthRadius * std::cos(ref_lat);
  const double target_north = (target_latitude_ - map_latitude_) * kRadians * kEarthRadius;
  if (!gps_alignment_ready_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
      "Waiting for GNSS-to-map calibration in map config; save a new map with map waypoints");
    return;
  }
  const double c = std::cos(gps_to_map_yaw_);
  const double s = std::sin(gps_to_map_yaw_);
  const double map_x = c * gps_east_ - s * gps_north_ + gps_to_map_x_;
  const double map_y = s * gps_east_ + c * gps_north_ + gps_to_map_y_;
  const double target_map_x = c * target_east - s * target_north + gps_to_map_x_;
  const double target_map_y = s * target_east + c * target_north + gps_to_map_y_;
  const double delta_x = target_map_x - map_x;
  const double delta_y = target_map_y - map_y;
  if (std::hypot(delta_x, delta_y) < 0.5) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
      "GPS heading target is only %.2f m from live GNSS (map current=(%.2f, %.2f), target=(%.2f, %.2f)); "
      "waiting for a target at least 0.5 m away",
      std::hypot(delta_x, delta_y), map_x, map_y, target_map_x, target_map_y);
    return;
  }

  const double yaw = std::atan2(delta_y, delta_x);
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.stamp = node_->now();
  pose.header.frame_id = map_frame_;
  pose.pose.pose.position.x = map_x;
  pose.pose.pose.position.y = map_y;
  pose.pose.pose.position.z = map_altitude_;
  pose.pose.pose.orientation.z = std::sin(yaw * 0.5);
  pose.pose.pose.orientation.w = std::cos(yaw * 0.5);

  pcl::PointXYZ query, nearest;
  query.x = pose.pose.pose.position.x;
  query.y = pose.pose.pose.position.y;
  query.z = map_altitude_;
  nearest = findClosestPointInMap(map_points_ptr_, query);
  pose.pose.pose.position.z = nearest.z;
  initial_pose_cov_msg_ = pose;
  manual_pose_received_ = true;
  gps_anchor_set_ = false;
  RCLCPP_INFO(node_->get_logger(),
    "Initialized NDT from calibrated GNSS/map waypoints: map=(%.3f, %.3f, %.3f), yaw=%.2f deg",
    pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z,
    yaw * 180.0 / 3.141592653589793);
}

pcl::PointXYZ NdtLocalizer::findClosestPointInMap(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & map_points_ptr, const pcl::PointXYZ & query_point)
{
  if (!map_points_ptr || map_points_ptr->empty()) {
    std::cerr << "No map points data !!." << std::endl;
    return query_point;
  }

  // The GPS altitude and PCD map-frame Z are different quantities. Select the
  // surface point by horizontal position, then use its map-frame height.
  double nearest_distance_squared = std::numeric_limits<double>::infinity();
  pcl::PointXYZ nearest = query_point;
  for (const auto & point : map_points_ptr->points) {
    const double dx = static_cast<double>(point.x) - query_point.x;
    const double dy = static_cast<double>(point.y) - query_point.y;
    const double distance_squared = dx * dx + dy * dy;
    if (std::isfinite(distance_squared) && distance_squared < nearest_distance_squared) {
      nearest_distance_squared = distance_squared;
      nearest = point;
    }
  }
  if (std::isfinite(nearest_distance_squared)) {
    std::cout << "Nearest map point by XY: " << nearest << " (horizontal distance "
              << std::sqrt(nearest_distance_squared) << " m)" << std::endl;
    return nearest;
  }
  std::cerr << "No finite map point found." << std::endl;
  return query_point;
}

bool NdtLocalizer::get_transform(
  const std::string & target_frame_id, const std::string & source_frame_id,
  const geometry_msgs::msg::TransformStamped::SharedPtr & transform_stamped_ptr,
  const rclcpp::Time & time_stamp)
{
  const std::string target_frame = remove_first_slash(target_frame_id);
  const std::string source_frame = remove_first_slash(source_frame_id);

  if (target_frame == source_frame) {
    setIdentityTransform(*transform_stamped_ptr, target_frame, source_frame, time_stamp);
    return true;
  }

  try {
    *transform_stamped_ptr = tf2_buffer_.lookupTransform(
      target_frame, source_frame, time_stamp, rclcpp::Duration::from_seconds(1.0));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "%s", ex.what());
    RCLCPP_ERROR(
      node_->get_logger(), "Please publish TF %s to %s",
      target_frame.c_str(), source_frame.c_str());

    setIdentityTransform(*transform_stamped_ptr, target_frame, source_frame, time_stamp);
    return false;
  }
  return true;
}

bool NdtLocalizer::get_transform(
  const std::string & target_frame_id, const std::string & source_frame_id,
  const geometry_msgs::msg::TransformStamped::SharedPtr & transform_stamped_ptr)
{
  const std::string target_frame = remove_first_slash(target_frame_id);
  const std::string source_frame = remove_first_slash(source_frame_id);

  if (target_frame == source_frame) {
    setIdentityTransform(*transform_stamped_ptr, target_frame, source_frame, node_->get_clock()->now());
    return true;
  }

  try {
    *transform_stamped_ptr = tf2_buffer_.lookupTransform(
      target_frame, source_frame, rclcpp::Time(0), rclcpp::Duration::from_seconds(1.0));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "%s", ex.what());
    RCLCPP_ERROR(
      node_->get_logger(), "Please publish TF %s to %s",
      target_frame.c_str(), source_frame.c_str());

    setIdentityTransform(*transform_stamped_ptr, target_frame, source_frame, node_->get_clock()->now());
    return false;
  }
  return true;
}

std::string NdtLocalizer::remove_first_slash(std::string frame_id)
{
  if (!frame_id.empty() && frame_id.front() == '/') {
    frame_id.erase(0, 1);
  }
  return frame_id;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("ndt_localizer_core");
  RCLCPP_INFO(node->get_logger(), "----> NDT Localizer Core Started.");
  NdtLocalizer ndt_localizer(node);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
