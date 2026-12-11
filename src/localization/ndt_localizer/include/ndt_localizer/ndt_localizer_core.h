#ifndef NDT_LOCALIZER__NDT_LOCALIZER_CORE_H_
#define NDT_LOCALIZER__NDT_LOCALIZER_CORE_H_

#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include <pcl/search/kdtree.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2/transform_datatypes.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

namespace YAML { class Node; }

class NdtLocalizer
{
public:
  explicit NdtLocalizer(const rclcpp::Node::SharedPtr & node);
  ~NdtLocalizer() = default;

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_points_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sensor_points_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr recovery_odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ndt_pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr ins_guess_pub_;
  rclcpp::TimerBase::SharedPtr ins_guess_timer_;

  std::string rviz_pose_topic_;
  std::string map_points_topic_;
  std::string current_points_topic_;
  std::string gnss_topic_;
  std::string map_file_;
  std::string initial_heading_target_file_;
  std::string ins_guess_topic_;
  struct InsGuessCalibration
  {
    double yaw, x, y, baseline, rmse;
  };
  InsGuessCalibration ins_guess_cal_{};
  bool ins_guess_cal_ready_{false};
  sensor_msgs::msg::NavSatFix::ConstSharedPtr ins_guess_fix_;
  bool ins_guess_odom_valid_{false};
  bool ins_guess_visible_{false};
  std::string ins_guess_last_rejection_;
  double ins_guess_last_stamp_{0.0};
  using SteadyTime = std::chrono::steady_clock::time_point;
  SteadyTime ins_guess_fix_received_{}, ins_guess_odom_received_{}, ins_guess_last_publish_{};
  pcl::PointXYZ ins_guess_map_min_, ins_guess_map_max_;
  double map_latitude_{0.0}, map_longitude_{0.0}, map_altitude_{0.0};
  double target_latitude_{0.0}, target_longitude_{0.0};
  bool has_heading_target_{false};
  double gps_east_{0.0}, gps_north_{0.0};
  double gps_stamp_sec_{0.0};
  bool gps_available_{false}, gps_alignment_ready_{false}, gps_alignment_from_config_{false},
    gps_anchor_set_{false};
  double anchor_gps_east_{0.0}, anchor_gps_north_{0.0};
  double anchor_map_x_{0.0}, anchor_map_y_{0.0};
  double gps_to_map_yaw_{0.0}, gps_to_map_x_{0.0}, gps_to_map_y_{0.0};
  bool manual_pose_received_{false};
  bool initial_pose_needs_map_z_{false};
  bool has_good_ndt_pose_{false};
  struct GnssSample { double stamp, east, north; };
  std::deque<GnssSample> gnss_history_;
  GnssSample gnss_recovery_anchor_{};
  Eigen::Vector2d gnss_recovery_anchor_xy_{Eigen::Vector2d::Zero()};
  bool have_gnss_recovery_anchor_{false};
  struct OdomSample { double stamp, x, y, yaw; };
  std::deque<OdomSample> recovery_odom_history_;
  OdomSample recovery_odom_anchor_{};
  Eigen::Matrix4f recovery_odom_anchor_pose_{Eigen::Matrix4f::Identity()};
  bool have_recovery_odom_anchor_{false};
  bool using_close_range_{false};
  double last_good_scan_sec_{0.0};
  double last_gnss_retry_sec_{0.0};
  std::size_t rejected_scans_{0};
  std::string ndt_pose_topic_;

  tf2_ros::Buffer tf2_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf2_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf2_broadcaster_;

  bool use_gnss_{true};
  geometry_msgs::msg::PoseWithCovarianceStamped initial_pose_cov_msg_;

  std::string veh_frame_{"veh"};
  std::string map_frame_{"map"};

  pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr map_points_ptr_;

  Eigen::Matrix4f last_good_trans_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f delta_trans_{Eigen::Matrix4f::Identity()};

  double max_measurement_range_{120.0};
  double voxel_leaf_size_{0.20};
  double map_voxel_leaf_size_{0.0};

  std::mutex ndt_map_mtx_;
  double converged_param_transform_probability_{4.5};
  std::map<std::string, std::string> key_value_stdmap_;

  pcl::search::KdTree<pcl::PointXYZ> ins_guess_height_index_;

  void init_params();
  void callback_init_pose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose_conv_msg_ptr);
  void callback_pointsmap(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud2_msg_ptr);
  void callback_pointcurrent(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud2_msg_ptr);
  void callback_gnss(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
  void callback_recovery_odom(const nav_msgs::msg::Odometry & msg);
  void load_ins_guess_calibration(const YAML::Node & entry);
  void update_ins_guess(bool allow_older_odom = false);
  void hide_ins_guess(const char * reason);
  visualization_msgs::msg::Marker ins_guess_marker_header() const;
  void try_initialize_from_gnss();
  bool gnss_at(double stamp, GnssSample & sample) const;
  bool recovery_odom_at(double stamp, OdomSample & sample) const;
  bool recovery_odom_prior(double scan_stamp, Eigen::Matrix4f & seed) const;
  void try_gnss_recovery_seed(double scan_stamp, Eigen::Matrix4f & seed);

  pcl::PointXYZ findClosestPointInMap(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & map_points_ptr,
    const pcl::PointXYZ & query_point);
  void removePointsByRange(
    const pcl::PointCloud<pcl::PointXYZ> & in_pcl,
    pcl::PointCloud<pcl::PointXYZ> & out_pcl,
    double min_range, double max_range);
  void downsampler(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & in,
    pcl::PointCloud<pcl::PointXYZ>::Ptr & out, double max_range);

  bool get_transform(
    const std::string & target_frame_id,
    const std::string & source_frame_id,
    const geometry_msgs::msg::TransformStamped::SharedPtr & transform_stamped_ptr,
    const rclcpp::Time & time_stamp);
  bool get_transform(
    const std::string & target_frame_id,
    const std::string & source_frame_id,
    const geometry_msgs::msg::TransformStamped::SharedPtr & transform_stamped_ptr);

  std::string remove_first_slash(std::string frame_id);
};

#endif  // NDT_LOCALIZER__NDT_LOCALIZER_CORE_H_
