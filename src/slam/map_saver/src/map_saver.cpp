#include <chrono>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <sys/stat.h>
#include <cerrno>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

namespace
{
constexpr double kDegreesToMeters = 6371000.0 * 3.141592653589793 / 180.0;
constexpr std::int64_t kMaxCalibrationStampSkewNs = 100000000;

bool ensure_directory(const std::string & path)
{
  if (path.empty()) {
    errno = EINVAL;
    return false;
  }

  if (::mkdir(path.c_str(), 0755) == 0) {
    return true;
  }

  if (errno == EEXIST) {
    struct stat info;
    if (::stat(path.c_str(), &info) != 0) {
      return false;
    }
    if (S_ISDIR(info.st_mode)) {
      return true;
    }
    errno = ENOTDIR;
    return false;
  }
  if (errno != ENOENT) {
    return false;
  }

  const auto end = path.find_last_not_of('/');
  const std::string normalized = path.substr(0, end + 1);
  const auto separator = normalized.find_last_of('/');
  if (separator == std::string::npos ||
      !ensure_directory(separator == 0 ? "/" : normalized.substr(0, separator))) {
    return false;
  }
  return ensure_directory(normalized);
}

std::string get_curr_time()
{
  const std::time_t raw_time = std::time(nullptr) + 8 * 60 * 60;
  std::tm tm_time = *std::gmtime(&raw_time);

  std::ostringstream ss;
  ss << std::setfill('0')
     << std::setw(4) << tm_time.tm_year + 1900 << "-"
     << std::setw(2) << tm_time.tm_mon + 1 << "-"
     << std::setw(2) << tm_time.tm_mday << "_"
     << std::setw(2) << tm_time.tm_hour << "-"
     << std::setw(2) << tm_time.tm_min << "-"
     << std::setw(2) << tm_time.tm_sec;
  return ss.str();
}
}  // namespace

class MapSaver
{
public:
  explicit MapSaver(const rclcpp::Node::SharedPtr & node)
  : node_(node), tf_buffer_(node_->get_clock()), tf_listener_(std::make_unique<tf2_ros::TransformListener>(tf_buffer_, node_))
  {
    point_cloud_topic_ = node_->declare_parameter<std::string>(
      "point_cloud_topic", "/laser_cloud_surround");
    gnss_origin_topic_ = node_->declare_parameter<std::string>("gnss_origin_topic", "/gnss_origin");
    gnss_topic_ = node_->declare_parameter<std::string>("gnss_topic", "/gnss");
    longitude_ = node_->declare_parameter<double>(
      "longitude", std::numeric_limits<double>::quiet_NaN());
    latitude_ = node_->declare_parameter<double>(
      "latitude", std::numeric_limits<double>::quiet_NaN());
    altitude_ = node_->declare_parameter<double>(
      "altitude", std::numeric_limits<double>::quiet_NaN());
    target_frame_ = node_->declare_parameter<std::string>("target_frame", "map");
    vehicle_frame_ = node_->declare_parameter<std::string>("vehicle_frame", "veh");
    require_gnss_ = node_->declare_parameter<bool>("require_gnss", true);
    save_timeout_sec_ = node_->declare_parameter<double>("save_timeout_sec", 60.0);
    wait_for_save_trigger_ = node_->declare_parameter<bool>("wait_for_save_trigger", false);
    allow_manual_only_save_ = node_->declare_parameter<bool>(
      "allow_manual_only_save", wait_for_save_trigger_);
    external_calibration_ = node_->declare_parameter<bool>("use_external_calibration", false);
    sample_step_m_ = node_->declare_parameter<double>("sample_step_m", 2.0);
    max_calibration_points_ = node_->declare_parameter<int>("max_calibration_points", 50);
    min_calibration_points_ = node_->declare_parameter<int>("min_calibration_points", 5);
    min_calibration_baseline_m_ =
      node_->declare_parameter<double>("min_calibration_baseline_m", 8.0);
    max_calibration_rmse_m_ = node_->declare_parameter<double>("max_calibration_rmse_m", 0.35);
    if (!std::isfinite(sample_step_m_) || sample_step_m_ <= 0.0 ||
      min_calibration_points_ < 2 || max_calibration_points_ < min_calibration_points_ ||
      !std::isfinite(min_calibration_baseline_m_) || min_calibration_baseline_m_ <= 0.0 ||
      !std::isfinite(max_calibration_rmse_m_) || max_calibration_rmse_m_ <= 0.0)
    {
      throw std::runtime_error("Invalid GNSS/map calibration sampling or quality parameters");
    }

    const char * home = std::getenv("HOME");
    const std::string default_map_dir =
      std::string(home ? home : ".") + "/ros2_workspace/src/map";
    map_dir_ = node_->declare_parameter<std::string>("map_dir", default_map_dir);
    if (!ensure_directory(map_dir_)) {
      throw std::runtime_error(
        "cannot create map directory: " + map_dir_ + ": " + std::strerror(errno));
    }

    filename_ = get_curr_time();

    sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      point_cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&MapSaver::on_map, this, std::placeholders::_1));
    RCLCPP_INFO(node_->get_logger(), "Saving map from %s into frame %s (%s)",
      point_cloud_topic_.c_str(), target_frame_.c_str(),
      wait_for_save_trigger_ ? "service-triggered" : "automatic");
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    if (external_calibration_) {
      gnss_map_points_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/map_saver/gnss_map_points", latched,
        std::bind(&MapSaver::on_external_calibration, this, std::placeholders::_1));
    } else {
      gnss_sub_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
        gnss_topic_, rclcpp::SensorDataQoS(),
        std::bind(&MapSaver::on_gnss, this, std::placeholders::_1));
      gnss_origin_sub_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
        gnss_origin_topic_, latched,
        [this](const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
          if (valid_fix(*msg) && !origin_received_) {
            latitude_ = msg->latitude;
            longitude_ = msg->longitude;
            altitude_ = msg->altitude;
            origin_received_ = true;
            RCLCPP_INFO(node_->get_logger(), "received GNSS map origin from %s", gnss_origin_topic_.c_str());
          }
        });
    }
    if (wait_for_save_trigger_) {
      save_service_ = node_->create_service<std_srvs::srv::Trigger>(
        "~/save", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          response->success = save_latest_map(response->message);
        });
    }
  }

  bool saved() const
  {
    return has_saved_flag_;
  }

  double save_timeout_sec() const
  {
    return save_timeout_sec_;
  }

private:
  struct GpsWaypoint
  {
    double distance, latitude, longitude, altitude;
    double map_x, map_y, map_z;
    std::int64_t gnss_stamp_ns, tf_stamp_ns;
  };

  struct Calibration
  {
    double baseline{0.0};
    double rmse{std::numeric_limits<double>::quiet_NaN()};
    double strength{0.0};
    std::string failure;
  };

  static bool valid_coordinates(double latitude, double longitude, double altitude)
  {
    return std::isfinite(latitude) && std::abs(latitude) <= 90.0 &&
      std::isfinite(longitude) && std::abs(longitude) <= 180.0 && std::isfinite(altitude);
  }

  static bool valid_fix(const sensor_msgs::msg::NavSatFix & fix)
  {
    return fix.status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX &&
      valid_coordinates(fix.latitude, fix.longitude, fix.altitude);
  }

  bool has_origin() const
  {
    return valid_coordinates(latitude_, longitude_, altitude_);
  }

  static Eigen::Vector2d local_enu(
    double latitude, double longitude, double ref_latitude, double ref_longitude)
  {
    return {(longitude - ref_longitude) * kDegreesToMeters *
      std::cos(ref_latitude * 3.141592653589793 / 180.0),
      (latitude - ref_latitude) * kDegreesToMeters};
  }

  void on_external_calibration(const std_msgs::msg::String::ConstSharedPtr msg)
  {
    try {
      const YAML::Node snapshot = YAML::Load(msg->data);
      const auto points = snapshot["points"];
      if (!points.IsSequence() || points.size() > static_cast<std::size_t>(max_calibration_points_)) {
        throw std::runtime_error("invalid external GNSS/map point count");
      }
      std::vector<GpsWaypoint> parsed;
      for (const auto & entry : points) {
        const GpsWaypoint point{
          entry["distance_m"].as<double>(), entry["latitude"].as<double>(),
          entry["longitude"].as<double>(), entry["altitude"].as<double>(),
          entry["map_x"].as<double>(), entry["map_y"].as<double>(), entry["map_z"].as<double>(),
          entry["gnss_stamp_ns"].as<std::int64_t>(), entry["tf_stamp_ns"].as<std::int64_t>()};
        if (!valid_coordinates(point.latitude, point.longitude, point.altitude) ||
          !std::isfinite(point.distance) || point.distance < 0 ||
          !std::isfinite(point.map_x) || !std::isfinite(point.map_y) ||
          !std::isfinite(point.map_z) || point.gnss_stamp_ns <= 0 || point.tf_stamp_ns <= 0 ||
          std::abs(point.gnss_stamp_ns - point.tf_stamp_ns) > kMaxCalibrationStampSkewNs ||
          (!parsed.empty() && (point.gnss_stamp_ns <= parsed.back().gnss_stamp_ns ||
          point.tf_stamp_ns <= parsed.back().tf_stamp_ns || point.distance <= parsed.back().distance)))
        {
          throw std::runtime_error("invalid or out-of-sync external GNSS/map waypoint");
        }
        parsed.push_back(point);
      }
      const auto origin = snapshot["origin"];
      if (origin && !origin.IsNull()) {
        const double latitude = origin["latitude"].as<double>();
        const double longitude = origin["longitude"].as<double>();
        const double altitude = origin["altitude"].as<double>();
        if (!valid_coordinates(latitude, longitude, altitude)) {
          throw std::runtime_error("invalid external GNSS origin");
        }
        latitude_ = latitude;
        longitude_ = longitude;
        altitude_ = altitude;
      }
      waypoints_ = std::move(parsed);
      external_snapshot_received_ = true;
      try_automatic_save();
    } catch (const std::exception & ex) {
      RCLCPP_WARN(node_->get_logger(), "invalid GNSS/map keypoints message: %s", ex.what());
    }
  }

  void on_gnss(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
  {
    if (!valid_fix(*msg) || !has_origin() ||
      msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000)
    {
      return;
    }
    const auto fix_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    geometry_msgs::msg::TransformStamped transform;
    try {
      // Use the actual stamp of the newest complete TF chain. A lookup at the
      // GNSS stamp could interpolate over a TF outage and hide the sample gap.
      transform = tf_buffer_.lookupTransform(target_frame_, vehicle_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }
    const auto tf_ns = rclcpp::Time(transform.header.stamp).nanoseconds();
    const auto & p = transform.transform.translation;
    if (fix_ns <= 0 || tf_ns <= 0 || std::abs(fix_ns - tf_ns) > kMaxCalibrationStampSkewNs ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    {
      return;
    }

    double distance = 0.0;
    if (!waypoints_.empty()) {
      const auto & previous = waypoints_.back();
      if (fix_ns <= previous.gnss_stamp_ns || tf_ns <= previous.tf_stamp_ns) {
        return;
      }
      const double slam_step = std::hypot(p.x - previous.map_x, p.y - previous.map_y);
      const double gnss_step = local_enu(msg->latitude, msg->longitude,
        previous.latitude, previous.longitude).norm();
      if (slam_step < sample_step_m_ || gnss_step < 0.7 * slam_step ||
        gnss_step > 1.3 * slam_step)
      {
        return;
      }
      distance = previous.distance + gnss_step;
    }

    waypoints_.push_back({
      distance, msg->latitude, msg->longitude, msg->altitude, p.x, p.y, p.z, fix_ns, tf_ns});
    if (waypoints_.size() > static_cast<std::size_t>(max_calibration_points_)) {
      // Keep the first and latest points. Thin the most densely sampled part
      // of the trajectory so long maps do not retain only the first 100 m.
      std::size_t remove = 1;
      for (std::size_t i = 2; i + 1 < waypoints_.size(); ++i) {
        if (waypoints_[i + 1].distance - waypoints_[i - 1].distance <
          waypoints_[remove + 1].distance - waypoints_[remove - 1].distance)
        {
          remove = i;
        }
      }
      waypoints_.erase(waypoints_.begin() + remove);
    }
    try_automatic_save();
  }

  Calibration assess_calibration() const
  {
    Calibration quality;
    if (!has_origin()) {
      quality.failure = "GNSS origin unavailable";
      return quality;
    }
    if (waypoints_.empty()) {
      quality.failure = "no time-paired GNSS/map points";
      return quality;
    }

    std::vector<Eigen::Vector2d> enu, map;
    Eigen::Vector2d enu_mean = Eigen::Vector2d::Zero();
    Eigen::Vector2d map_mean = Eigen::Vector2d::Zero();
    for (const auto & p : waypoints_) {
      enu.push_back(local_enu(p.latitude, p.longitude, latitude_, longitude_));
      map.emplace_back(p.map_x, p.map_y);
      enu_mean += enu.back();
      map_mean += map.back();
    }
    enu_mean /= map.size();
    map_mean /= map.size();
    double dot = 0.0, cross = 0.0;
    for (std::size_t i = 0; i < map.size(); ++i) {
      const Eigen::Vector2d a = enu[i] - enu_mean;
      const Eigen::Vector2d b = map[i] - map_mean;
      dot += a.dot(b);
      cross += a.x() * b.y() - a.y() * b.x();
      for (std::size_t j = 0; j < i; ++j) {
        quality.baseline = std::max(quality.baseline, (map[i] - map[j]).norm());
      }
    }
    quality.strength = std::hypot(dot, cross);
    if (quality.strength > 0 && std::isfinite(quality.strength)) {
      const Eigen::Rotation2Dd rotation(std::atan2(cross, dot));
      double squared_error = 0.0;
      for (std::size_t i = 0; i < map.size(); ++i) {
        squared_error += (rotation * (enu[i] - enu_mean) - (map[i] - map_mean)).squaredNorm();
      }
      quality.rmse = std::sqrt(squared_error / map.size());
    }
    if (map.size() < static_cast<std::size_t>(min_calibration_points_)) {
      quality.failure = "not enough time-paired GNSS/map points";
    } else if (quality.baseline < min_calibration_baseline_m_) {
      quality.failure = "GNSS/map calibration baseline too short";
    } else if (!std::isfinite(quality.strength) || quality.strength < 10.0) {
      quality.failure = "GNSS/map calibration rotation is underconstrained";
    } else if (!std::isfinite(quality.rmse) || quality.rmse > max_calibration_rmse_m_) {
      quality.failure = "GNSS/map calibration RMSE exceeds limit";
    }
    return quality;
  }

  bool save_latest_map(std::string & message)
  {
    if (!latest_map_) {
      message = "No map cloud received yet.";
      return false;
    }
    if (external_calibration_ && !external_snapshot_received_) {
      message = "Waiting for external GNSS/map calibration snapshot.";
      return false;
    }
    const auto quality = assess_calibration();
    if (!quality.failure.empty() && require_gnss_ && !allow_manual_only_save_) {
      message = quality.failure;
      return false;
    }
    if (!save_map(latest_map_, quality)) {
      message = "Map save failed; inspect map_saver log.";
      return false;
    }
    message = quality.failure.empty() ? "Saved PCD with valid GNSS/map calibration" :
      "Saved PCD for manual RViz localization only: " + quality.failure;
    return true;
  }

  void try_automatic_save()
  {
    if (!wait_for_save_trigger_ && latest_map_ && !has_saved_flag_) {
      std::string result;
      if (save_latest_map(result)) {
        RCLCPP_INFO(node_->get_logger(), "%s", result.c_str());
      } else {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "%s", result.c_str());
      }
    }
  }

  void on_map(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    if (has_saved_flag_) return;
    latest_map_ = msg;
    try_automatic_save();
  }

  void save_config(const Calibration & quality)
  {
    const std::string save_path_yaml = map_dir_ + "/config.yaml";

    YAML::Emitter out;
    out << YAML::BeginSeq;
    out << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "name" << YAML::Value << filename_ + ".pcd";
    out << YAML::Key << "longitude" << YAML::Value << longitude_;
    out << YAML::Key << "latitude" << YAML::Value << latitude_;
    out << YAML::Key << "altitude" << YAML::Value << altitude_;
    out << YAML::Key << "calibration_point_count" << YAML::Value << waypoints_.size();
    out << YAML::Key << "calibration_baseline_m" << YAML::Value << quality.baseline;
    out << YAML::Key << "calibration_rmse_m" << YAML::Value;
    if (std::isfinite(quality.rmse)) {
      out << quality.rmse;
    } else {
      out << YAML::Null;
    }
    out << YAML::Key << "calibration_valid" << YAML::Value << quality.failure.empty();
    if (!quality.failure.empty()) {
      out << YAML::Key << "calibration_invalid_reason" << YAML::Value << quality.failure;
    }
    out << YAML::Key << "gnss_points" << YAML::Value << YAML::BeginSeq;
    for (std::size_t i = 0; i < waypoints_.size(); ++i) {
      const auto & point = waypoints_[i];
      out << YAML::BeginMap;
      out << YAML::Key << "index" << YAML::Value << i;
      out << YAML::Key << "distance_m" << YAML::Value << point.distance;
      out << YAML::Key << "longitude" << YAML::Value << point.longitude;
      out << YAML::Key << "latitude" << YAML::Value << point.latitude;
      out << YAML::Key << "altitude" << YAML::Value << point.altitude;
      out << YAML::Key << "map_x" << YAML::Value << point.map_x;
      out << YAML::Key << "map_y" << YAML::Value << point.map_y;
      out << YAML::Key << "map_z" << YAML::Value << point.map_z;
      out << YAML::Key << "gnss_stamp_ns" << YAML::Value << point.gnss_stamp_ns;
      out << YAML::Key << "tf_stamp_ns" << YAML::Value << point.tf_stamp_ns;
      out << YAML::EndMap;
    }
    out << YAML::EndSeq;
    out << YAML::EndMap;
    out << YAML::EndSeq;

    std::ofstream fout(save_path_yaml, std::ios::app);
    if (!fout.is_open()) {
      throw std::runtime_error("fail to save map configuration");
    }
    fout << out.c_str() << std::endl;
  }

  bool save_map(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg, const Calibration & quality)
  {
    if (has_saved_flag_) return true;

    pcl::PointCloud<pcl::PointXYZI>::Ptr point_cloud_pcl(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *point_cloud_pcl);
    if (point_cloud_pcl->empty()) {
      RCLCPP_WARN(node_->get_logger(), "map point cloud is empty; waiting for the next update");
      return false;
    }

    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_.lookupTransform(
        target_frame_, msg->header.frame_id, rclcpp::Time(0),
        rclcpp::Duration::from_seconds(1.0));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_ERROR(node_->get_logger(), "%s", ex.what());
      return false;
    }

    const Eigen::Affine3d veh_to_rslidar_affine = tf2::transformToEigen(transform);
    const Eigen::Matrix4f veh_to_rslidar_matrix = veh_to_rslidar_affine.matrix().cast<float>();
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_pcl(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::transformPointCloud(*point_cloud_pcl, *transformed_pcl, veh_to_rslidar_matrix);

    const std::string pcd_filename = map_dir_ + "/" + filename_ + ".pcd";
    if (pcl::io::savePCDFileASCII(pcd_filename, *transformed_pcl) != 0) {
      RCLCPP_ERROR(node_->get_logger(), "failed to save point cloud map to %s", pcd_filename.c_str());
      return false;
    }
    if (has_origin()) {
      save_config(quality);
    }

    has_saved_flag_ = true;
    RCLCPP_INFO(node_->get_logger(), "point cloud map has saved to %s", pcd_filename.c_str());
    return true;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_origin_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gnss_map_points_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
  tf2_ros::Buffer tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string point_cloud_topic_;
  std::string gnss_origin_topic_;
  std::string gnss_topic_;
  std::string target_frame_;
  std::string vehicle_frame_;
  std::string map_dir_;
  std::string filename_;
  bool require_gnss_{true};
  double save_timeout_sec_{60.0};
  bool allow_manual_only_save_{false};
  bool external_calibration_{false};
  bool external_snapshot_received_{false};
  bool origin_received_{false};
  double sample_step_m_{2.0};
  int max_calibration_points_{50};
  int min_calibration_points_{5};
  double min_calibration_baseline_m_{8.0};
  double max_calibration_rmse_m_{0.35};
  bool wait_for_save_trigger_{false};
  sensor_msgs::msg::PointCloud2::ConstSharedPtr latest_map_;
  std::vector<GpsWaypoint> waypoints_;
  double longitude_{std::numeric_limits<double>::quiet_NaN()};
  double latitude_{std::numeric_limits<double>::quiet_NaN()};
  double altitude_{std::numeric_limits<double>::quiet_NaN()};
  bool has_saved_flag_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("map_saver");
  RCLCPP_INFO(node->get_logger(), "map_saver started.");
  MapSaver saver(node);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  const auto start = std::chrono::steady_clock::now();
  rclcpp::Rate rate(20);
  while (rclcpp::ok() && !saver.saved()) {
    executor.spin_some();
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >
        saver.save_timeout_sec()) {
      RCLCPP_ERROR(node->get_logger(), "cannot save map due to no data in pointcloud topic");
      rclcpp::shutdown();
      return -4;
    }
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}
