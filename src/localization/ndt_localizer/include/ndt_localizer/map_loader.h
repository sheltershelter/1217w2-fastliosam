#ifndef NDT_LOCALIZER__MAP_LOADER_H_
#define NDT_LOCALIZER__MAP_LOADER_H_

#include <limits>
#include <memory>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

class MapLoader
{
public:
  explicit MapLoader(const rclcpp::Node::SharedPtr & node);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_points_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr transform_timer_;
  geometry_msgs::msg::TransformStamped tfs_;

  std::string map_name_;
  std::string map_file_;
  std::string map_topic_;
  std::string map_dir_;
  std::string map_config_path_;

  double longitude_map_ori_{0.0};
  double latitude_map_ori_{0.0};
  double altitude_map_ori_{0.0};
  double longitude_now_{std::numeric_limits<double>::quiet_NaN()};
  double latitude_now_{std::numeric_limits<double>::quiet_NaN()};
  double altitude_now_{std::numeric_limits<double>::quiet_NaN()};
  bool transform_published_{false};

  void GPStoXY(double lon, double lat, double ref_lon, double ref_lat, double & X, double & Y);
  void publishMapAndTransform();
};

#endif  // NDT_LOCALIZER__MAP_LOADER_H_
