// Copyright 2021 Tier IV, Inc.
// SPDX-License-Identifier: Apache-2.0
// Adapted from Autoware Universe 0.53.1, ScanGroundFilterComponent (non-grid mode).
// https://github.com/autowarefoundation/autoware_universe/blob/0.53.1/perception/autoware_ground_segmentation/src/scan_ground_filter/node.cpp

#include "lidar_preprocess/scan_ground_filter.h"

#include <algorithm>
#include <cmath>

namespace lidar_preprocess {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct ScanPoint
{
    std::size_t candidate_index;
    float radius;
};

struct PointCentroid
{
    float radius_sum = 0.0f;
    float height_sum = 0.0f;
    std::size_t count = 0;

    void add(float radius, float height)
    {
        radius_sum += radius;
        height_sum += height;
        ++count;
    }

    float average_radius() const { return radius_sum / count; }
    float average_height() const { return height_sum / count; }
};

}  // namespace

std::vector<bool> classify_scan_ground(
    const pcl::PointCloud<pcl::PointXYZI> & cloud,
    const std::vector<std::size_t> & candidates,
    float ground_z,
    const ScanGroundFilterSettings & settings)
{
    const float ray_angle = settings.radial_divider_angle_deg * (kPi / 180.0);
    const float global_slope_limit = std::tan(settings.global_slope_max_angle_deg * (kPi / 180.0));
    const float local_slope_limit = settings.local_slope_max_angle_deg * (kPi / 180.0);
    std::vector<std::vector<ScanPoint>> rays(std::ceil(2.0 * kPi / ray_angle));
    std::vector<bool> non_ground(candidates.size());

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto & point = cloud[candidates[i]];
        const double angle = std::atan2(point.x, point.y);
        const double azimuth = angle < 0.0 ? angle + 2.0 * kPi : angle;
        const auto ray_index = static_cast<std::size_t>(azimuth / ray_angle);
        rays[std::min(ray_index, rays.size() - 1)].push_back({i, std::hypot(point.x, point.y)});
    }

    for (auto & ray : rays) {
        std::sort(ray.begin(), ray.end(), [](const ScanPoint & a, const ScanPoint & b) {
            return a.radius < b.radius;
        });

        PointCentroid ground_cluster;
        float prev_ground_radius = 0.0f;
        float prev_ground_height = 0.0f;
        float prev_ground_slope = 0.0f;
        pcl::PointXYZ prev_point(0.0f, 0.0f, 0.0f);
        bool have_previous = false;
        bool prev_is_obstacle = false;

        for (const auto & sample : ray) {
            const auto & point = cloud[candidates[sample.candidate_index]];
            const float height = point.z - ground_z;
            const Eigen::Vector3f delta(point.x - prev_point.x, point.y - prev_point.y,
                                        height - prev_point.z);
            const bool close = delta.norm() <
                sample.radius * ray_angle + settings.split_points_distance_tolerance;
            const bool use_centroid = close && ground_cluster.count > 0;
            const float height_delta = height -
                (use_centroid ? ground_cluster.average_height() : prev_ground_height);
            const float radius_delta = sample.radius -
                (use_centroid ? ground_cluster.average_radius() : prev_ground_radius);
            const float global_slope = sample.radius > 0.0f ? height / sample.radius : 0.0f;

            const bool follows_ground = have_previous && !prev_is_obstacle && close &&
                std::abs(height_delta) < settings.split_height_distance;
            const bool is_obstacle = global_slope > global_slope_limit ||
                (!follows_ground &&
                 std::atan2(height_delta, radius_delta) - prev_ground_slope > local_slope_limit);
            non_ground[sample.candidate_index] = is_obstacle;

            if (!is_obstacle) {
                if (!follows_ground) {
                    ground_cluster = {};
                }
                ground_cluster.add(sample.radius, height);
                prev_ground_radius = sample.radius;
                prev_ground_height = height;
                prev_ground_slope =
                    std::atan2(ground_cluster.average_height(), ground_cluster.average_radius());
            }
            prev_point = pcl::PointXYZ(point.x, point.y, height);
            have_previous = true;
            prev_is_obstacle = is_obstacle;
        }
    }
    return non_ground;
}

}  // namespace lidar_preprocess
