#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lidar_preprocess {

inline bool xy_to_grid_cell(double x, double y, double resolution, int grid_width,
                            int & gx, int & gy)
{
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(resolution) ||
        resolution <= 0.0 || grid_width <= 0) return false;
    const int half = grid_width / 2;
    const double ix = std::floor(x / resolution + 0.5) + half;
    const double iy = std::floor(y / resolution + 0.5) + half;
    if (ix < 0 || ix >= grid_width || iy < 0 || iy >= grid_width) return false;
    gx = static_cast<int>(ix);
    gy = static_cast<int>(iy);
    return true;
}

// Classify all dynamic seeds before appending rejected ground; the dynamic
// input may also be the rejected output. Do not expand from rejected ground.
inline std::size_t filter_ground_near_dynamic_cells(
    const pcl::PointCloud<pcl::PointXYZI> & dynamic_cloud,
    const pcl::PointCloud<pcl::PointXYZI> & ground_cloud,
    double resolution, int grid_width, int dilation_cells,
    pcl::PointCloud<pcl::PointXYZI> & kept_ground,
    pcl::PointCloud<pcl::PointXYZI> * rejected_ground = nullptr)
{
    if (grid_width <= 0 || !std::isfinite(resolution) || resolution <= 0.0 || dynamic_cloud.empty()) {
        kept_ground = ground_cloud;
        kept_ground.width = kept_ground.size();
        kept_ground.height = 1;
        return 0;
    }
    const auto linear = [grid_width](int x, int y) {
        return static_cast<std::size_t>(y) * grid_width + x;
    };
    std::vector<std::uint8_t> mask(static_cast<std::size_t>(grid_width) * grid_width, 0);
    const int radius = std::max(0, std::min(dilation_cells, grid_width - 1));
    for (const auto & point : dynamic_cloud) {
        int x, y;
        if (!xy_to_grid_cell(point.x, point.y, resolution, grid_width, x, y)) continue;
        const int x_end = x + std::min(radius, grid_width - 1 - x);
        const int y_end = y + std::min(radius, grid_width - 1 - y);
        for (int row = std::max(0, y - radius); row <= y_end; ++row)
            for (int col = std::max(0, x - radius); col <= x_end; ++col)
                mask[linear(col, row)] = 1;
    }

    kept_ground.clear();
    kept_ground.header = ground_cloud.header;
    kept_ground.is_dense = ground_cloud.is_dense;
    kept_ground.reserve(ground_cloud.size());
    std::size_t dropped = 0;
    for (const auto & point : ground_cloud) {
        int x, y;
        if (xy_to_grid_cell(point.x, point.y, resolution, grid_width, x, y) && mask[linear(x, y)]) {
            ++dropped;
            if (rejected_ground) rejected_ground->push_back(point);
        } else {
            kept_ground.push_back(point);
        }
    }
    kept_ground.width = kept_ground.size();
    kept_ground.height = 1;
    if (rejected_ground) {
        rejected_ground->width = rejected_ground->size();
        rejected_ground->height = 1;
        rejected_ground->is_dense = rejected_ground->is_dense && ground_cloud.is_dense;
    }
    return dropped;
}

}  // namespace lidar_preprocess
