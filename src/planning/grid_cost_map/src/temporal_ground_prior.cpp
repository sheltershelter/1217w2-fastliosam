#include "common/terrain_cost.hpp"
#include "grid_cost_map/build_cost_map.h"
#include "grid_cost_map/local_terrain_geometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <tf2/utils.h>

BuildCostMap::CloudMessage::ConstSharedPtr BuildCostMap::ScanAt(const CloudQueue & queue, const rclcpp::Time & stamp)
{
  for (auto it = queue.rbegin(); it != queue.rend(); ++it) {
    if (std::abs((rclcpp::Time((*it)->header.stamp) - stamp).nanoseconds()) <= 2000)
      return *it;
  }
  return nullptr;
}

void BuildCostMap::UpdateTemporalGround(const rclcpp::Time & stamp, const tf2::Transform * pose,
                                        const CloudMessage * ground, const CloudMessage * non_ground,
                                        std::vector<grid_map::Index> & front_obstacles)
{
  using Cell = std::pair<int, int>;
  const int64_t now = stamp.nanoseconds();
  const int64_t clock = node_->now().nanoseconds();
  const double age = (clock - now) * 1e-9;
  const bool fresh = now > 0 && age >= -0.10 && age <= temporal_ground_max_age_sec_;
  // Both observation and lookup use the projected ground footprint. The height
  // of a return above it must not shift its veto sideways when the vehicle tilts.
  const auto world_key = [&](double x, double y) -> Cell {
    const auto w = *pose * tf2::Vector3(x, y, local_ground_z_);
    return {int(std::floor(w.x() / local_map_res_)), int(std::floor(w.y() / local_map_res_))};
  };
  std::set<Cell> local_ground, local_non_ground, world_ground, world_non_ground;
  struct ElevationStats {
    double sum = 0.0;
    double min = std::numeric_limits<double>::infinity();
    double max = -std::numeric_limits<double>::infinity();
    unsigned count = 0;
  };
  std::map<Cell, ElevationStats> ground_elevations;
  const bool collect_elevations = temporal_ground_kalman_fusion_ && fresh && ground && non_ground &&
      (now != last_temporal_scan_ || clock < last_temporal_clock_);
  const auto collect = [&](const CloudMessage * msg, std::set<Cell> & local, std::set<Cell> & world,
                           bool measure_elevation) {
    if (!msg || msg->data.empty()) return;
    pcl::PointCloud<PointType> points;
    pcl::fromROSMsg(*msg, points);
    for (const auto & p : points) {
      grid_map::Index index;
      if (!std::isfinite(p.x + p.y + p.z) || p.x < -0.8 || p.x > 8.0 ||
          std::abs(p.y) > 2.5 || std::abs(p.z) > 3.0 ||
          !local_map_.getIndex(grid_map::Position(p.x, p.y), index)) continue;
      local.emplace(index.x(), index.y());
      if (pose) {
        const auto key = world_key(p.x, p.y);
        world.insert(key);
        if (measure_elevation) {
          const double z = (*pose * tf2::Vector3(p.x, p.y, p.z)).z();
          auto & stats = ground_elevations[key];
          stats.sum += z;
          stats.min = std::min(stats.min, z);
          stats.max = std::max(stats.max, z);
          ++stats.count;
        }
      }
    }
  };
  collect(ground, local_ground, world_ground, collect_elevations);
  collect(non_ground, local_non_ground, world_non_ground, false);
  for (const auto & cell : local_non_ground) {
    const grid_map::Index index(cell.first, cell.second);
    if (!local_ground.count(cell) && local_map_.at("elevation", index) <= terrain_height_dead_)
      local_map_.at("traversability", index) = std::numeric_limits<float>::quiet_NaN();
  }

  if (clock < last_temporal_clock_) {
    temporal_cells_.clear();
    last_temporal_scan_ = 0;
  }
  last_temporal_clock_ = clock;
  if (!pose || now <= 0 || age < -0.10 || now < last_temporal_scan_) return;
  const auto oldest = std::max<int64_t>(1, std::max(clock, now) -
      static_cast<int64_t>(temporal_ground_window_sec_ * 1e9));
  if (now < oldest) return;
  const auto oldest_hard = temporal_hard_window_sec_ > 0.0 ?
      std::max<int64_t>(1, std::max(clock, now) - static_cast<int64_t>(temporal_hard_window_sec_ * 1e9)) :
      std::max(clock, now) + 1;
  const bool repeated = now == last_temporal_scan_;
  const double dt = (now - last_temporal_scan_) * 1e-9;
  if (last_temporal_scan_ > 0) {
    const double yaw_change = std::remainder(tf2::getYaw(pose->getRotation()) -
        tf2::getYaw(last_temporal_pose_.getRotation()), 2.0 * M_PI);
    // Trial envelope: 2 m/s translation, 1 rad/s yaw, plus pose noise.
    if ((pose->getOrigin() - last_temporal_pose_.getOrigin()).length() > 0.10 + 2.0 * dt ||
        std::abs(yaw_change) > 0.10 + dt)
      temporal_cells_.clear();
  }
  last_temporal_scan_ = now;
  last_temporal_pose_ = *pose;
  for (auto it = temporal_cells_.begin(); it != temporal_cells_.end();) {
    if (it->second.last_ground < oldest && it->second.blocked < oldest) it = temporal_cells_.erase(it);
    else ++it;
  }

  const double half = 0.5 * local_map_res_;
  const auto u = pose->getBasis() * tf2::Vector3(half, 0, 0);
  const auto v = pose->getBasis() * tf2::Vector3(0, half, 0);
  const double ex = std::abs(u.x()) + std::abs(v.x()), ey = std::abs(u.y()) + std::abs(v.y());
  // Separating axes of a projected local square and a world grid square.
  const auto footprint = [&](const grid_map::Position & p, auto visit) {
    const auto c = *pose * tf2::Vector3(p.x(), p.y(), local_ground_z_);
    const double eps = local_map_res_ * 1e-8;
    for (int x = int(std::floor((c.x() - ex + eps) / local_map_res_));
         x <= int(std::floor((c.x() + ex - eps) / local_map_res_)); ++x) {
      for (int y = int(std::floor((c.y() - ey + eps) / local_map_res_));
           y <= int(std::floor((c.y() + ey - eps) / local_map_res_)); ++y) {
        const double dx = (x + 0.5) * local_map_res_ - c.x(), dy = (y + 0.5) * local_map_res_ - c.y();
        const auto separated = [&](const tf2::Vector3 & side, const tf2::Vector3 & other) {
          return std::abs(dx * side.y() - dy * side.x()) >
              std::abs(other.x() * side.y() - other.y() * side.x()) +
              half * (std::abs(side.x()) + std::abs(side.y()));
        };
        if (!separated(u, v) && !separated(v, u)) visit(Cell{x, y});
      }
    }
  };
  const auto block = [&](const Cell & cell, bool hard) {
    auto & e = temporal_cells_[cell];
    e.first_ground = e.last_ground = 0;
    e.ground_obs_count = 0;
    e.mean_z = e.var_z = 0.0;
    e.blocked = now;
    if (hard) e.hard = now;
  };
  const auto remember_hard = [&](const grid_map::Index & i) {
    grid_map::Position p;
    local_map_.getPosition(i, p);
    // Store one world cell per measured hard cell. Expand only on lookup,
    // so consecutive projections do not widen a narrow obstacle twice.
    block(world_key(p.x(), p.y()), true);
  };
  for (const auto & cell : world_non_ground) block(cell, false);
  for (const auto & i : front_obstacles) remember_hard(i);
  for (grid_map::GridMapIterator it(local_map_); !it.isPastEnd(); ++it) {
    const auto h = local_map_.at("elevation", *it);
    const bool measured_geometry_hard = enable_local_terrain_geometry_ && std::isfinite(h) &&
        (continuousHeightCost(local_map_.at("terrain_step", *it)) >= 0.99 ||
         continuousHeightCost(local_map_.at("terrain_roughness", *it)) >= 0.99) &&
        local_map_.at("traversability", *it) >= 0.99;
    if ((std::isfinite(h) && continuousHeightCost(h) >= 0.99) || measured_geometry_hard)
      remember_hard(*it);
  }
  if (fresh && ground && non_ground && !repeated) {
    for (const auto & cell : world_ground) {
      auto & e = temporal_cells_[cell];
      if (e.blocked >= oldest) continue;
      const auto stats = ground_elevations.find(cell);
      if (stats != ground_elevations.end()) {
        const double dt_cell = e.last_ground > 0 ? (now - e.last_ground) * 1e-9 : 0.0;
        const auto & z = stats->second;
        local_terrain::kalmanUpdateElevation(e.mean_z, e.var_z, e.ground_obs_count,
            z.sum / z.count, z.max - z.min, dt_cell);
      }
      e.first_ground = e.last_ground;
      e.last_ground = now;
    }
  }

  for (grid_map::GridMapIterator it(local_map_); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    local_map_.getPosition(*it, p);
    if (p.x() < -0.8 || p.x() > 5.0 || std::abs(p.y()) > 2.0) continue;
    auto & cost = local_map_.at("traversability", *it);
    if (std::isfinite(cost) && cost >= 0.99) continue;
    bool hard = false, veto = false;
    footprint(p, [&](const Cell & cell) {
      const auto found = temporal_cells_.find(cell);
      if (found == temporal_cells_.end()) return;
      hard |= found->second.hard >= oldest_hard;
      veto |= found->second.blocked >= oldest;
    });
    // Keep live hard cells everywhere, but only replay historical hard cells
    // ahead of the vehicle origin. A rear observation still vetoes ground fill.
    if (hard && p.x() >= 0.0) {
      front_obstacles.push_back(*it);
      continue;
    }
    if (veto) {
      if (!std::isfinite(local_map_.at("elevation", *it)))
        cost = std::numeric_limits<float>::quiet_NaN();
      continue;
    }
    if (!fresh || !ground || !non_ground || std::isfinite(cost)) continue;
    const auto center = temporal_cells_.find(world_key(p.x(), p.y()));
    if (center != temporal_cells_.end() && center->second.first_ground >= oldest &&
        center->second.last_ground < now) {
      const auto & evidence = center->second;
      if (temporal_ground_kalman_fusion_ && evidence.ground_obs_count >= 2) {
        const double age_cell = std::max(0.0, (now - evidence.last_ground) * 1e-9);
        cost = local_terrain::kalmanTemporalCost(evidence.var_z, age_cell, temporal_ground_cost_,
            temporal_ground_std_dead_m_, terrain_height_dead_, terrain_height_lethal_);
      } else {
        cost = float(temporal_ground_cost_) / terrain_cost::lethal;
      }
    }
  }
}
