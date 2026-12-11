#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <geometry_msgs/msg/point.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>

namespace terrain_mppi
{
struct FootprintRisk
{
  int soft{0};
  bool unknown{false};
  bool hard{false};
};

class RectangularFootprint
{
public:
  void configure(const std::vector<geometry_msgs::msg::Point> & footprint)
  {
    half_length_ = half_width_ = 0.0;
    for (const auto & p : footprint) {
      half_length_ = std::max(half_length_, std::abs(p.x));
      half_width_ = std::max(half_width_, std::abs(p.y));
    }
    if (half_length_ <= 0.0 || half_width_ <= 0.0) {
      throw std::invalid_argument("Configure a positive-length and positive-width footprint");
    }
  }

  FootprintRisk evaluate(const nav2_costmap_2d::Costmap2D & map, double x, double y, double yaw) const
  {
    if (!std::isfinite(x + y + yaw)) return {0, false, true};
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double extent_x = std::abs(c) * half_length_ + std::abs(s) * half_width_;
    const double extent_y = std::abs(s) * half_length_ + std::abs(c) * half_width_;
    unsigned int i0, j0, i1, j1;
    if (!map.worldToMap(x - extent_x, y - extent_y, i0, j0) ||
        !map.worldToMap(x + extent_x, y + extent_y, i1, j1)) {
      return {0, false, true};
    }
    const double cell_reach_local = 0.5 * map.getResolution() * (std::abs(c) + std::abs(s));
    const auto * costs = map.getCharMap();
    const auto width = map.getSizeInCellsX();
    FootprintRisk risk;
    for (unsigned int j = j0; j <= j1; ++j) {
      for (unsigned int i = i0; i <= i1; ++i) {
        double cell_x, cell_y;
        map.mapToWorld(i, j, cell_x, cell_y);
        const double dx = cell_x - x, dy = cell_y - y;
        if (std::abs(dx * c + dy * s) > half_length_ + cell_reach_local ||
            std::abs(-dx * s + dy * c) > half_width_ + cell_reach_local) continue;
        const int cost = costs[static_cast<std::size_t>(j) * width + i];
        if (cost == nav2_costmap_2d::NO_INFORMATION) risk.unknown = true;
        else if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return {0, false, true};
        else risk.soft = std::max(risk.soft, cost);
      }
    }
    return risk;
  }

private:
  double half_length_{0.0};
  double half_width_{0.0};
};
}
