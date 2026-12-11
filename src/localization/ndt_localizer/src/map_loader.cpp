#include "ndt_localizer/map_loader.h"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

#include <pcl/io/pcd_io.h>

namespace
{
constexpr char kMapFrame[] = "map";
constexpr char kOdomFrame[] = "odom";
constexpr double kPi = 3.14159265358979323846;
}  // namespace

MapLoader::MapLoader(const rclcpp::Node::SharedPtr & node)
: node_(node),
  broadcaster_(std::make_unique<tf2_ros::StaticTransformBroadcaster>(node_))
{
  map_name_ = node_->declare_parameter<std::string>("map_name", "");
  map_file_ = node_->declare_parameter<std::string>("map_file", "");
  map_topic_ = node_->declare_parameter<std::string>("map_topic", "/global_laser_cloud_map");
  longitude_now_ =
    node_->declare_parameter<double>("longitude", std::numeric_limits<double>::quiet_NaN());
  latitude_now_ =
    node_->declare_parameter<double>("latitude", std::numeric_limits<double>::quiet_NaN());
  altitude_now_ =
    node_->declare_parameter<double>("altitude", std::numeric_limits<double>::quiet_NaN());
  node_->declare_parameter<double>("longitude_map_ori", 0.0);
  node_->declare_parameter<double>("latitude_map_ori", 0.0);
  node_->declare_parameter<double>("altitude_map_ori", 0.0);

  map_points_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
    map_topic_, rclcpp::QoS(1).transient_local().reliable());

  map_dir_ = ament_index_cpp::get_package_share_directory("ndt_localizer") + "/map";
  map_config_path_ = map_dir_ + "/config.yaml";

  if (map_file_.empty()) {
  YAML::Node yaml_config;
  try {
    yaml_config = YAML::LoadFile(map_config_path_);
  } catch (const YAML::Exception & e) {
    RCLCPP_FATAL(node_->get_logger(), "failed to load map config %s: %s",
      map_config_path_.c_str(), e.what());
    throw std::runtime_error("failed to load map config");
  }

  if (!yaml_config.IsSequence() || yaml_config.size() == 0) {
    RCLCPP_FATAL(node_->get_logger(), "map config is empty: %s", map_config_path_.c_str());
    throw std::runtime_error("empty map config");
  }

  auto load_entry = [&](std::size_t index) {
      const auto entry = yaml_config[index];
      map_name_ = entry["name"].as<std::string>();
      longitude_map_ori_ = entry["longitude"].as<double>();
      latitude_map_ori_ = entry["latitude"].as<double>();
      altitude_map_ori_ = entry["altitude"].as<double>();
    };

  bool found = false;
  if (map_name_.empty()) {
    load_entry(yaml_config.size() - 1);
    found = true;
  } else {
    for (std::size_t i = 0; i < yaml_config.size(); ++i) {
      if (yaml_config[i]["name"].as<std::string>() == map_name_) {
        load_entry(i);
        found = true;
        break;
      }
    }
  }

  if (!found) {
    RCLCPP_ERROR(node_->get_logger(),
      "load map configuration failed, fallback to latest map: %s",
      map_name_.c_str());
    load_entry(yaml_config.size() - 1);
  }

  node_->set_parameter(rclcpp::Parameter("longitude_map_ori", longitude_map_ori_));
  node_->set_parameter(rclcpp::Parameter("latitude_map_ori", latitude_map_ori_));
  node_->set_parameter(rclcpp::Parameter("altitude_map_ori", altitude_map_ori_));
  } else if (map_file_.front() != '/') {
    throw std::runtime_error("map_file must be an absolute path");
  }

  const std::string pcd_file_path = map_file_.empty() ? map_dir_ + "/" + map_name_ : map_file_;
  sensor_msgs::msg::PointCloud2 pcd_msg_in;
  if (pcl::io::loadPCDFile(pcd_file_path, pcd_msg_in) < 0) {
    RCLCPP_FATAL(node_->get_logger(), "load map failed: %s", pcd_file_path.c_str());
    throw std::runtime_error("load map failed");
  }

  if (pcd_msg_in.width == 0) {
    RCLCPP_FATAL(node_->get_logger(), "empty pcd map output: %s", pcd_file_path.c_str());
    throw std::runtime_error("empty pcd map");
  }

  pcd_msg_in.header.frame_id = kMapFrame;
  pcd_msg_in.header.stamp = node_->get_clock()->now();
  map_points_pub_->publish(pcd_msg_in);
  RCLCPP_INFO(node_->get_logger(), "have load map and publish successfully: %s",
    pcd_file_path.c_str());

  if (!map_file_.empty()) {
    tfs_.header.stamp = node_->get_clock()->now();
    tfs_.header.frame_id = kMapFrame;
    tfs_.child_frame_id = kOdomFrame;
    tfs_.transform.rotation.w = 1.0;
    broadcaster_->sendTransform(tfs_);
    transform_published_ = true;
    return;
  }

  transform_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&MapLoader::publishMapAndTransform, this));
  publishMapAndTransform();
}

void MapLoader::GPStoXY(
  double lon, double lat, double ref_lon, double ref_lat, double & X, double & Y)
{
  constexpr double CONSTANTS_RADIUS_OF_EARTH = 6371000.0;

  lon = lon / 180.0 * kPi;
  lat = lat / 180.0 * kPi;
  ref_lon = ref_lon / 180.0 * kPi;
  ref_lat = ref_lat / 180.0 * kPi;

  const double sin_lat = std::sin(lat);
  const double cos_lat = std::cos(lat);
  const double ref_sin_lat = std::sin(ref_lat);
  const double ref_cos_lat = std::cos(ref_lat);
  const double cos_d_lon = std::cos(lon - ref_lon);
  const double sin_d_lon = std::sin(lon - ref_lon);

  const double arg = std::max(-1.0, std::min(1.0,
    ref_sin_lat * sin_lat + ref_cos_lat * cos_lat * cos_d_lon));
  const double c = std::acos(arg);

  double k = 1.0;
  if (std::abs(c) > 1e-3) {
    k = c / std::sin(c);
  }

  X = k * cos_lat * sin_d_lon * CONSTANTS_RADIUS_OF_EARTH;
  Y = k * (ref_cos_lat * sin_lat - ref_sin_lat * cos_lat * cos_d_lon) *
    CONSTANTS_RADIUS_OF_EARTH;
}

void MapLoader::publishMapAndTransform()
{
  if (transform_published_) {
    if (transform_timer_) {
      transform_timer_->cancel();
    }
    return;
  }

  double longitude = longitude_now_;
  double latitude = latitude_now_;
  double altitude = altitude_now_;
  node_->get_parameter("longitude", longitude);
  node_->get_parameter("latitude", latitude);
  node_->get_parameter("altitude", altitude);

  if (!std::isfinite(longitude) || !std::isfinite(latitude) || !std::isfinite(altitude)) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000, "waiting for gnss location data ...");
    return;
  }

  longitude_now_ = longitude;
  latitude_now_ = latitude;
  altitude_now_ = altitude;

  double X = 0.0;
  double Y = 0.0;
  GPStoXY(longitude_now_, latitude_now_, longitude_map_ori_, latitude_map_ori_, X, Y);
  const double Z = altitude_now_ - altitude_map_ori_;

  tfs_.header.stamp = node_->get_clock()->now();
  tfs_.header.frame_id = kMapFrame;
  tfs_.child_frame_id = kOdomFrame;
  tfs_.transform.translation.x = X;
  tfs_.transform.translation.y = Y;
  tfs_.transform.translation.z = Z;
  tfs_.transform.rotation.x = 0.0;
  tfs_.transform.rotation.y = 0.0;
  tfs_.transform.rotation.z = 0.0;
  tfs_.transform.rotation.w = 1.0;
  broadcaster_->sendTransform(tfs_);

  transform_published_ = true;
  if (transform_timer_) {
    transform_timer_->cancel();
  }
  RCLCPP_INFO_ONCE(node_->get_logger(), "have load map configuration successfully!");
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("map_loader");
  RCLCPP_INFO(node->get_logger(), "----> Map Loader Started.");
  MapLoader map_loader(node);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
