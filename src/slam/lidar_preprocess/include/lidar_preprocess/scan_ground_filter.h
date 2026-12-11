#ifndef LIDAR_PREPROCESS_SCAN_GROUND_FILTER_H
#define LIDAR_PREPROCESS_SCAN_GROUND_FILTER_H

#include <cstddef>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lidar_preprocess {

struct ScanGroundFilterSettings
{
    float global_slope_max_angle_deg = 10.0f;
    float local_slope_max_angle_deg = 10.0f;
    float radial_divider_angle_deg = 1.0f;
    float split_points_distance_tolerance = 0.2f;
    float split_height_distance = 0.02f;
};

// The returned mask is indexed in candidate order. True marks a non-ground point.
std::vector<bool> classify_scan_ground(
    const pcl::PointCloud<pcl::PointXYZI> & cloud,
    const std::vector<std::size_t> & candidates,
    float ground_z,
    const ScanGroundFilterSettings & settings);

}  // namespace lidar_preprocess

#endif
