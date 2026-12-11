#include "grid_cost_map/build_cost_map.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>

namespace
{
struct GroundSample
{
  Eigen::Vector3d design;
  double height;
};

bool fitGround(const std::vector<GroundSample> & samples, Eigen::Vector3d & plane)
{
  if (samples.size() < 9) return false;
  Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
  Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
  for (const auto & sample : samples) {
    normal.noalias() += sample.design * sample.design.transpose();
    rhs.noalias() += sample.design * sample.height;
  }
  const Eigen::LDLT<Eigen::Matrix3d> solver(normal);
  if (solver.info() != Eigen::Success || solver.vectorD().minCoeff() < 1e-8) return false;
  plane = solver.solve(rhs);
  return plane.allFinite();
}
}

void BuildCostMap::ApplyGlobalObstacleCandidates(const pcl::PointCloud<PointType> & cloud,
                                                 nav_msgs::msg::OccupancyGrid & grid) const
{
  const int width = grid.info.width;
  const int height = grid.info.height;
  const double resolution = global_map_res_;
  const auto & origin = grid.info.origin.position;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<double> lowest(grid.data.size(), nan);
  std::vector<std::pair<std::size_t, float>> returns;
  returns.reserve(cloud.size());
  for (const auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    const double x = (p.x - origin.x) / resolution, y = (p.y - origin.y) / resolution;
    if (x < 0.0 || y < 0.0 || x >= width || y >= height) continue;
    const auto k = static_cast<std::size_t>(y) * width + static_cast<int>(x);
    lowest[k] = std::fmin(lowest[k], p.z);
    returns.emplace_back(k, p.z);
  }

  // Fit the surrounding road from nearby cells, excluding the center of the
  // candidate obstacle. A cell containing only its top remains detectable.
  struct Neighbor { int x, y; Eigen::Vector3d design; };
  constexpr double radius = 0.86;
  // The regular 0.2 m grid covers the tested operating range. Bound startup
  // work if a custom map requests a much finer resolution.
  if (radius / resolution > 12.0) return;
  const int reach = std::floor(radius / resolution);
  std::vector<Neighbor> offsets;
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      const double distance = std::hypot(dx, dy) * resolution;
      if (distance >= 0.27 && distance <= radius + 1e-9)
        offsets.push_back({dx, dy, Eigen::Vector3d(1.0, dx * resolution, dy * resolution)});
    }
  }
  std::vector<double> ground(grid.data.size(), nan);
  std::vector<GroundSample> samples;
  std::vector<double> heights;
  for (std::size_t k = 0; k < lowest.size(); ++k) {
    if (!std::isfinite(lowest[k])) continue;
    const int x = k % width, y = k / width;
    samples.clear();
    heights.clear();
    for (const auto & n : offsets) {
      const int nx = x + n.x, ny = y + n.y;
      if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
      const double z = lowest[static_cast<std::size_t>(ny) * width + nx];
      if (!std::isfinite(z)) continue;
      samples.push_back({n.design, z});
      heights.push_back(z);
    }
    if (heights.size() < 9) continue;
    std::sort(heights.begin(), heights.end());
    const double median = (heights[(heights.size() - 1) / 2] + heights[heights.size() / 2]) * 0.5;
    samples.erase(std::remove_if(samples.begin(), samples.end(), [&](const GroundSample & s) {
      return std::abs(s.height - median) >= 0.23;
    }), samples.end());
    Eigen::Vector3d plane;
    for (const double tolerance : {0.075, 0.055}) {
      if (!fitGround(samples, plane)) break;
      samples.erase(std::remove_if(samples.begin(), samples.end(), [&](const GroundSample & s) {
        return std::abs(s.height - s.design.dot(plane)) >= tolerance;
      }), samples.end());
    }
    if (!fitGround(samples, plane) || plane.tail<2>().norm() > 0.31) continue;
    unsigned quadrants = 0;
    double squared_error = 0.0;
    for (const auto & s : samples) {
      quadrants |= 1u << (int(s.design[1] >= 0) + 2 * int(s.design[2] >= 0));
      const auto error = s.height - s.design.dot(plane);
      squared_error += error * error;
    }
    if (quadrants == 15 && squared_error / samples.size() <= 0.028 * 0.028) ground[k] = plane[0];
  }

  cv::Mat1b occupied(height, width, uchar{0});
  std::vector<int> hits(grid.data.size(), 0);
  for (const auto & p : returns) {
    const double dz = p.second - ground[p.first];
    if (dz >= 0.18 && dz <= std::min(0.79, global_overhead_clearance_)) {
      occupied.data[p.first] = 1;
      ++hits[p.first];
    }
  }
  cv::Mat labels, stats, centroids;
  const int count = cv::connectedComponentsWithStats(occupied, labels, stats, centroids, 8);
  std::vector<int> cluster_hits(count, 0);
  std::vector<bool> keep(count, true);
  keep[0] = false;
  for (std::size_t k = 0; k < hits.size(); ++k) {
    if (!hits[k]) continue;
    const int cluster = labels.ptr<int>()[k];
    cluster_hits[cluster] += hits[k];
    if (grid.data[k] < 0 || grid.data[k] > 35) keep[cluster] = false;
  }
  for (int k = 1; k < count; ++k) {
    const int extent = std::max(stats.at<int>(k, cv::CC_STAT_WIDTH), stats.at<int>(k, cv::CC_STAT_HEIGHT));
    keep[k] = keep[k] && cluster_hits[k] >= 4 && stats.at<int>(k, cv::CC_STAT_AREA) >= 2 &&
      extent * resolution <= 1.2 + 1e-9;
  }
  std::size_t cells = 0;
  for (std::size_t k = 0; k < hits.size(); ++k) {
    if (keep[labels.ptr<int>()[k]]) {
      grid.data[k] = 70;
      ++cells;
    }
  }
  RCLCPP_INFO(node_->get_logger(), "Static obstacle candidates: raised %zu global grid cells to cost 70", cells);
}
