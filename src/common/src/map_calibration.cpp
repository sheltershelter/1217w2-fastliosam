/*****************************************************************************************
功能：消除GNSS天线安装误差，完成GNSS标定，修正由于稳态误差引起的点云地图转角偏差
*****************************************************************************************/

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <common/srv/map_calibration.hpp>
#include <can_unpack/msg/imu_gnss.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/utils.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

namespace
{
constexpr double kPi = 3.14159265358979323846;

bool ensure_directory(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  if (::mkdir(path.c_str(), 0755) == 0) {
    return true;
  }
  return errno == EEXIST;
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

void gps_to_xy(
  double lon, double lat, double ref_lon, double ref_lat,
  double & x, double & y)
{
  constexpr double kEarthRadius = 6371000.0;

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

  const double arg_raw =
    ref_sin_lat * sin_lat + ref_cos_lat * cos_lat * cos_d_lon;
  const double arg = std::max(-1.0, std::min(1.0, arg_raw));
  const double c = std::acos(arg);

  double k = 1.0;
  if (std::abs(c) > 1e-3) {
    k = c / std::sin(c);
  }

  x = static_cast<double>(k * cos_lat * sin_d_lon * kEarthRadius);
  y = static_cast<double>(k * (ref_cos_lat * sin_lat - ref_sin_lat * cos_lat * cos_d_lon) *
    kEarthRadius);
}
}  // namespace

class MapCalibrationApp
{
public:
  explicit MapCalibrationApp(const rclcpp::Node::SharedPtr & node)
  : node_(node),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(node_)),
    pcd_cloud_(std::make_shared<pcl::PointCloud<pcl::PointXYZI>>())
  {
    map_name_ = node_->declare_parameter<std::string>("map_name", "");
    map_topic_ = node_->declare_parameter<std::string>("map_topic", "/global_laser_cloud_map");

    map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      map_topic_, rclcpp::QoS(1).transient_local().reliable());

    imu_gnss_sub_ = node_->create_subscription<can_unpack::msg::ImuGnss>(
      "/imu_gnss", rclcpp::SensorDataQoS(),
      std::bind(&MapCalibrationApp::imu_gnss_callback, this, std::placeholders::_1));

    calibration_server_ = node_->create_service<common::srv::MapCalibration>(
      "/map_calibration",
      std::bind(
        &MapCalibrationApp::map_calibration_callback, this,
        std::placeholders::_1, std::placeholders::_2));

    load_map_configuration();
    load_map();
    publish_map();
  }

private:
  void load_map_configuration()
  {
    const std::string yaml_path =
      ament_index_cpp::get_package_share_directory("common") + "/map/config.yaml";
    const YAML::Node yaml_config = YAML::LoadFile(yaml_path);
    if (!yaml_config || yaml_config.size() == 0) {
      throw std::runtime_error("there's no map configuration");
    }

    if (map_name_.empty()) {
      const int index = static_cast<int>(yaml_config.size()) - 1;
      map_name_ = yaml_config[index]["name"].as<std::string>();
      longitude_ori_ = yaml_config[index]["longitude"].as<double>();
      latitude_ori_ = yaml_config[index]["latitude"].as<double>();
      altitude_ori_ = yaml_config[index]["altitude"].as<double>();
      return;
    }

    bool has_found = false;
    for (std::size_t i = 0; i < yaml_config.size(); ++i) {
      if (yaml_config[i]["name"].as<std::string>() == map_name_) {
        longitude_ori_ = yaml_config[i]["longitude"].as<double>();
        latitude_ori_ = yaml_config[i]["latitude"].as<double>();
        altitude_ori_ = yaml_config[i]["altitude"].as<double>();
        has_found = true;
        break;
      }
    }

    if (!has_found) {
      const int index = static_cast<int>(yaml_config.size()) - 1;
      RCLCPP_ERROR(
        node_->get_logger(), "load map configuration failed, fallback to latest map: %s",
        map_name_.c_str());
      map_name_ = yaml_config[index]["name"].as<std::string>();
      longitude_ori_ = yaml_config[index]["longitude"].as<double>();
      latitude_ori_ = yaml_config[index]["latitude"].as<double>();
      altitude_ori_ = yaml_config[index]["altitude"].as<double>();
    }
  }

  void load_map()
  {
    const std::string map_dir = ament_index_cpp::get_package_share_directory("common") + "/map";
    pcd_file_path_ = map_dir + "/" + map_name_;

    if (pcl::io::loadPCDFile(pcd_file_path_, *pcd_cloud_) == -1) {
      throw std::runtime_error("load map failed: " + pcd_file_path_);
    }

    if (pcd_cloud_->empty()) {
      throw std::runtime_error("empty pcd map output");
    }

    RCLCPP_INFO(node_->get_logger(), "have load map successfully: %s", pcd_file_path_.c_str());
  }

  void publish_map()
  {
    sensor_msgs::msg::PointCloud2 map_msg;
    pcl::toROSMsg(*pcd_cloud_, map_msg);
    map_msg.header.frame_id = "map";
    map_msg.header.stamp = node_->now();
    map_pub_->publish(map_msg);
  }

  void save_pcd()
  {
    Eigen::Affine3d transformation(Eigen::AngleAxisd(-trans_angle_, Eigen::Vector3d::UnitZ()));
    pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_pcd(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::transformPointCloud(*pcd_cloud_, *transformed_pcd, transformation);
    pcl::io::savePCDFileASCII(pcd_file_path_, *transformed_pcd);
    RCLCPP_INFO(node_->get_logger(), "modified point cloud map has saved to %s", pcd_file_path_.c_str());
  }

  void imu_gnss_callback(const can_unpack::msg::ImuGnss::SharedPtr msg)
  {
    double x = 0.0;
    double y = 0.0;
    gps_to_xy(msg->longitude, msg->latitude, longitude_ori_, latitude_ori_, x, y);
    const double z = msg->altitude - altitude_ori_;
    double yaw = (90.0 - msg->head) / 180.0 * M_PI;
    if (yaw < -M_PI) {
    yaw += 2.0 * kPi;
    }

    tf2::Transform tf;
    tf.setOrigin(tf2::Vector3(x, y, z));
    tf2::Quaternion tf_quat;
    tf_quat.setRPY(0.0, 0.0, yaw);
    tf.setRotation(tf_quat);

    tf2::Transform rotation;
    {
      std::lock_guard<std::mutex> lock(trans_angle_mutex_);
      tf2::Quaternion rotation_quat;
      rotation_quat.setRPY(0.0, 0.0, trans_angle_);
      rotation.setRotation(rotation_quat);
    }

    geometry_msgs::msg::TransformStamped tfs;
    tfs.header.stamp = msg->header.stamp;
    tfs.header.frame_id = "map";
    tfs.child_frame_id = "veh";
    tfs.transform = tf2::toMsg(rotation * tf);
    tf_broadcaster_->sendTransform(tfs);
  }

  bool map_calibration_callback(
    std::shared_ptr<common::srv::MapCalibration::Request> req,
    std::shared_ptr<common::srv::MapCalibration::Response> resp)
  {
    std::lock_guard<std::mutex> lock(trans_angle_mutex_);

    if (req->save_map) {
      save_pcd();
    } else {
      const double delta_angle_rad = req->delta_angle_deg / 180.0 * kPi;
      trans_angle_ += delta_angle_rad;
      if (trans_angle_ < -kPi) {
        trans_angle_ += 2.0 * kPi;
      } else if (trans_angle_ > kPi) {
        trans_angle_ -= 2.0 * kPi;
      }
    }

    resp->angle_rad = trans_angle_;
    resp->angle_deg = trans_angle_ * 180.0 / kPi;
    return true;
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Subscription<can_unpack::msg::ImuGnss>::SharedPtr imu_gnss_sub_;
  rclcpp::Service<common::srv::MapCalibration>::SharedPtr calibration_server_;

  pcl::PointCloud<pcl::PointXYZI>::Ptr pcd_cloud_;

  std::string map_name_;
  std::string map_topic_;
  std::string pcd_file_path_;

  double longitude_ori_{0.0};
  double latitude_ori_{0.0};
  double altitude_ori_{0.0};
  double trans_angle_{0.0};
  std::mutex trans_angle_mutex_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("map_calibration");
  try {
    MapCalibrationApp app(node);
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return -1;
  }

  rclcpp::shutdown();
  return 0;
}
