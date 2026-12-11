#pragma once

#include "common/terrain_cost.hpp"
#include <grid_map_core/GridMap.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace local_terrain
{
struct GeometryParams
{
  double local_ground_z = -0.1225;
  double height_dead_m = 0.06;
  double height_lethal_m = 0.15;
  double ramp_allowance_deg = 12.0;
  double max_plane_dz_m = 0.35;
};

inline void computeLocalTerrainGeometry(grid_map::GridMap & map, const GeometryParams & params,
                                        std::vector<std::uint8_t> * consistent_neighbors = nullptr)
{
  for (const std::string & name : {std::string("terrain_step"), std::string("terrain_roughness"),
                                  std::string("terrain_normal_x"), std::string("terrain_normal_y"),
                                  std::string("terrain_normal_z")}) {
    constexpr float initial = std::numeric_limits<float>::quiet_NaN();
    if (map.exists(name)) map[name].setConstant(initial);
    else map.add(name, initial);
  }
  const auto & low = map.get("elevation_low");
  const auto & elevation = map.get("elevation");
  auto & step = map["terrain_step"];
  auto & roughness = map["terrain_roughness"];
  auto & nx = map["terrain_normal_x"];
  auto & ny = map["terrain_normal_y"];
  auto & nz = map["terrain_normal_z"];
  const auto size = map.getSize();
  if (consistent_neighbors)
    consistent_neighbors->assign(static_cast<std::size_t>(size(0)) * size(1), 0);
  const bool unshifted = (map.getStartIndex() == 0).all();
  const double res = map.getResolution();
  const double ramp_dz = res * std::tan(params.ramp_allowance_deg * M_PI / 180.0);
  const std::array<grid_map::Index, 4> axial{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
  const auto inside = [&](const grid_map::Index & n) {
    return (n >= 0).all() && (n < size).all();
  };
  const auto hard = [&](const grid_map::Index & n) {
    return elevation(n(0), n(1)) + 1e-6 >= params.height_lethal_m;
  };

  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    const auto i = *it;
    const double zc = low(i(0), i(1));
    if (!std::isfinite(zc)) continue;
    grid_map::Position center;
    map.getPosition(i, center);
    const auto positionOffset = [&](const grid_map::Index & index) -> grid_map::Position {
      if (unshifted) return grid_map::Position((i(0) - index(0)) * res, (i(1) - index(1)) * res);
      grid_map::Position pos;
      map.getPosition(index, pos);
      return pos - center;
    };
    double max_step = 0.0;
    for (const auto & offset : axial) {
      const grid_map::Index n = i + offset;
      if (!inside(n) || hard(n)) continue;
      const double z = low(n(0), n(1));
      if (!std::isfinite(z)) continue;
      const grid_map::Position neighbor = center + positionOffset(n);
      // Attribute a discontinuity to the surface entered from the vehicle side.
      if (neighbor.squaredNorm() > center.squaredNorm() + 1e-6) continue;
      const double dz = zc - z;
      if (dz < 0.0 && std::abs(z - params.local_ground_z) >= std::abs(zc - params.local_ground_z)) {
        const bool supported = std::any_of(axial.begin(), axial.end(), [&](const grid_map::Index & axis) {
          const grid_map::Index support = n + axis;
          return !(support == i).all() && inside(support) &&
                 std::abs(low(support(0), support(1)) - z) <= params.height_dead_m;
        });
        if (!supported) continue;
      }
      double difference = std::abs(dz);
      const grid_map::Index previous = n + offset;
      if (inside(previous) && !hard(previous)) {
        const double prior_dz = z - low(previous(0), previous(1));
        if (prior_dz * dz > 0.0 && std::abs(prior_dz) <= ramp_dz)
          difference = std::abs(dz - prior_dz);
      }
      max_step = std::max(max_step, difference);
    }
    step(i(0), i(1)) = max_step;

    struct Point { double x, y, z; };
    std::array<Point, 9> points;
    int count = 0;
    std::uint8_t consistent = 0;
    Point mean{0.0, 0.0, 0.0};
    for (int a = -1; a <= 1; ++a) {
      for (int b = -1; b <= 1; ++b) {
        const grid_map::Index n(i(0) + a, i(1) + b);
        if (!inside(n) || hard(n)) continue;
        const double height = low(n(0), n(1));
        if (!std::isfinite(height)) continue;
        const double difference = std::abs(height - zc);
        if ((a || b) && difference <= params.height_dead_m) ++consistent;
        if (difference > params.max_plane_dz_m) continue;
        const auto offset = positionOffset(n);
        const Point p{offset.x(), offset.y(), height};
        points[count++] = p;
        mean.x += p.x;
        mean.y += p.y;
        mean.z += p.z;
      }
    }
    if (consistent_neighbors)
      (*consistent_neighbors)[static_cast<std::size_t>(i(0)) * size(1) + i(1)] = consistent;
    if (count < 4) continue;
    mean.x /= count;
    mean.y /= count;
    mean.z /= count;
    double sxx = 0, sxy = 0, syy = 0, sxz = 0, syz = 0;
    for (int j = 0; j < count; ++j) {
      const double x = points[j].x - mean.x, y = points[j].y - mean.y, z = points[j].z - mean.z;
      sxx += x * x; sxy += x * y; syy += y * y; sxz += x * z; syz += y * z;
    }
    const double det = sxx * syy - sxy * sxy;
    if (det <= 1e-6 * res * res * res * res) continue;
    const double a = (syy * sxz - sxy * syz) / det, b = (sxx * syz - sxy * sxz) / det;
    roughness(i(0), i(1)) = std::abs(zc - (mean.z - a * mean.x - b * mean.y));
    const double norm_inverse = 1.0 / std::sqrt(a * a + b * b + 1.0);
    nx(i(0), i(1)) = -a * norm_inverse;
    ny(i(0), i(1)) = -b * norm_inverse;
    nz(i(0), i(1)) = norm_inverse;
  }
}

constexpr double kKalmanMinVar = 0.015 * 0.015;
constexpr double kKalmanProcessVarRate = 1e-4;

inline void kalmanUpdateElevation(double & mean_z, double & var_z, int & obs_count,
                                  double z_obs, double cell_spread, double dt_sec)
{
  const double r = cell_spread * cell_spread + kKalmanMinVar;
  if (obs_count <= 0) {
    mean_z = z_obs;
    var_z = r;
    obs_count = 1;
    return;
  }
  const double predicted = var_z + kKalmanProcessVarRate * std::max(0.0, dt_sec);
  const double innovation = z_obs - mean_z;
  const double s = predicted + r;
  const double gain = predicted / s;
  mean_z += gain * innovation;
  var_z = std::max(1e-5, (1.0 - gain) * predicted);
  if (innovation * innovation > 9.0 * s) var_z = std::max(var_z, innovation * innovation);
  ++obs_count;
}

inline double kalmanTemporalCost(double var_z, double age_sec, int base_cost, double std_dead_m,
                                 double height_dead_m, double height_lethal_m)
{
  const double base = double(base_cost) / terrain_cost::lethal;
  const double std_z = std::sqrt(std::max(0.0, var_z) + kKalmanProcessVarRate * std::max(0.0, age_sec));
  if (std_z <= std_dead_m) return base;
  constexpr double soft_max = double(terrain_cost::soft_max) / terrain_cost::lethal;
  const double fraction = (2.0 * std_z - height_dead_m) / (height_lethal_m - height_dead_m);
  return std::max(base, std::min(soft_max, fraction * soft_max));
}
inline std::vector<std::uint8_t> filterGlobalLethalComponents(
    int rows, int cols, const std::vector<std::uint8_t> & lethal_mask,
    const std::vector<int> & elevated_counts, int min_component_cells, int min_elevated_points,
    std::size_t * demoted_cells = nullptr, std::size_t * demoted_components = nullptr)
{
  if (demoted_cells) *demoted_cells = 0;
  if (demoted_components) *demoted_components = 0;
  if (rows <= 0 || cols <= 0) return {};
  const std::size_t n = static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
  if (lethal_mask.size() != n || elevated_counts.size() != n ||
      (min_component_cells <= 0 && min_elevated_points <= 0)) return lethal_mask;

  std::vector<std::uint8_t> visited(n, 0), confirmed(n, 0);
  std::vector<std::size_t> queue;
  for (std::size_t seed = 0; seed < n; ++seed) {
    if (!lethal_mask[seed] || visited[seed]) continue;
    queue.clear();
    queue.push_back(seed);
    visited[seed] = 1;
    std::int64_t total_elevated = 0;
    for (std::size_t head = 0; head < queue.size(); ++head) {
      const auto cell = queue[head];
      const int r = cell / cols, c = cell % cols;
      total_elevated += elevated_counts[cell];
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          const int nr = r + dr, nc = c + dc;
          if ((dr == 0 && dc == 0) || nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
          const auto next = static_cast<std::size_t>(nr) * cols + nc;
          if (!lethal_mask[next] || visited[next]) continue;
          visited[next] = 1;
          queue.push_back(next);
        }
      }
    }
    // Strong point support can also confirm a narrow obstacle spanning too few cells.
    const bool keep = (queue.size() >= static_cast<std::size_t>(std::max(0, min_component_cells)) &&
        total_elevated >= min_elevated_points) ||
        (min_elevated_points > 0 && total_elevated >= 2LL * min_elevated_points);
    if (keep) {
      for (const auto cell : queue) confirmed[cell] = 1;
    } else {
      if (demoted_cells) *demoted_cells += queue.size();
      if (demoted_components) ++*demoted_components;
    }
  }
  return confirmed;
}
}  // namespace local_terrain
