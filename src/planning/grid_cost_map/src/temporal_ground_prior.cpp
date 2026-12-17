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
                                        std::vector<grid_map::Index> & front_obstacles, bool exact_pose)
{
  using Cell = std::pair<int, int>;
  const int64_t now = stamp.nanoseconds();
  const int64_t clock = node_->now().nanoseconds();
  const double age = (clock - now) * 1e-9;
  const bool fresh = now > 0 && age >= -0.10 && age <= temporal_ground_max_age_sec_;
  // Both observation and lookup use the projected ground footprint. The height
  // of a return above it must not shift its veto sideways when the vehicle tilts.
  const auto key_of = [&](const tf2::Vector3 & w) -> Cell {
    return {int(std::floor(w.x() / local_map_res_)), int(std::floor(w.y() / local_map_res_))};
  };
  const auto world_key = [&](double x, double y) {
    return key_of(*pose * tf2::Vector3(x, y, local_ground_z_));
  };
  std::set<Cell> local_ground, local_non_ground, world_ground, world_non_ground;
  std::map<Cell, temporal_obstacle::Bounds> obstacle_bounds;
  const bool dynamic = enable_dynamic_obstacle_memory_;
  const bool review = enable_temporal_obstacle_review_;
  const bool reliable = review && fresh && ground && non_ground && exact_pose &&
      !ground->data.empty() && !non_ground->data.empty();
  struct ElevationStats {
    double sum = 0.0;
    double min = std::numeric_limits<double>::infinity();
    double max = -std::numeric_limits<double>::infinity();
    unsigned count = 0;
    bool low_cost = true;
  };
  std::map<Cell, ElevationStats> ground_elevations;
  const bool collect_elevations = (temporal_ground_kalman_fusion_ || dynamic) && fresh && ground && non_ground &&
      (now != last_temporal_scan_ || clock < last_temporal_clock_);
  // Include followers in the motion observations. Do not extend the area
  // where history can fill missing terrain or make rear cells traversable.
  const double observation_min_x = dynamic ? -3.0 : -0.8;
  std::vector<tf2::Vector3> rear_returns;
  std::vector<temporal_obstacle::RearHistoryReview::Hard> hard_sources;
  bool rear_input = enable_rear_history_review_ && reliable &&
      ground->header.frame_id=="veh" && non_ground->header.frame_id=="veh";
  if (rear_input) {
    try {
      const auto tf = buffer_.lookupTransform("veh", "rslidar_link", stamp);
      const auto & t = tf.transform.translation;
      rear_input = std::abs(t.x+.003)<1e-5 && std::abs(t.y)<1e-5 && std::abs(t.z-.5525)<1e-5;
    } catch (const tf2::TransformException &) {
      rear_input = false;
    }
    if (non_ground->width > 100000 || non_ground->height!=1) rear_input=false;
    if (rear_input) rear_returns.reserve(non_ground->width);
  }
  const auto collect = [&](const CloudMessage * msg, std::set<Cell> & local, std::set<Cell> & world,
                           bool measure_elevation) {
    if (!msg || msg->data.empty()) return;
    pcl::PointCloud<PointType> points;
    pcl::fromROSMsg(*msg, points);
    for (const auto & p : points) {
      if (rear_input && msg==non_ground && std::isfinite(p.x+p.y+p.z) &&
          std::abs(p.z)<=3.0 && p.x<=.6)
        rear_returns.emplace_back(p.x,p.y,p.z);
      grid_map::Index index;
      if (!std::isfinite(p.x + p.y + p.z) || p.x < observation_min_x || p.x > 8.0 ||
          std::abs(p.y) > 2.5 || std::abs(p.z) > 3.0 ||
          !local_map_.getIndex(grid_map::Position(p.x, p.y), index)) continue;
      if (p.x >= -0.8) local.emplace(index.x(), index.y());
      if (pose) {
        const auto projected = *pose * tf2::Vector3(p.x, p.y, local_ground_z_);
        const auto key = key_of(projected);
        if (review && msg == non_ground) {
          auto & box = obstacle_bounds[key];
          box.add(projected.x(), projected.y());
          const auto physical = *pose * tf2::Vector3(p.x, p.y, p.z);
          box.add(physical.x(), physical.y());
        }
        world.insert(key);
        if (measure_elevation) {
          const double z = (*pose * tf2::Vector3(p.x, p.y, p.z)).z();
          auto & stats = ground_elevations[key];
          if (dynamic) {
            const auto value = local_map_.at("traversability", index);
            stats.low_cost &= std::isfinite(value) && value >= 0 && value <= .50;
          }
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
    // A small intra-cell height spread does not rule out a measured step
    // relative to its neighbors. Never downgrade that obstacle to unknown.
    if (dynamic && local_map_.at("traversability", index) > .50f) continue;
    if (!local_ground.count(cell) && local_map_.at("elevation", index) <= terrain_height_dead_)
      local_map_.at("traversability", index) = std::numeric_limits<float>::quiet_NaN();
  }

  const auto suppress_unverified = [&]() {
    obstacle_memory_.interrupt();
    for (grid_map::GridMapIterator it(local_map_); !it.isPastEnd(); ++it) {
      auto & value = local_map_.at("traversability", *it);
      if (value <= .50f) value = std::numeric_limits<float>::quiet_NaN();
    }
  };
  // Seed only tentative obstacle records during initialization. Keep real
  // hard cells visible, withhold low-cost output and do not learn ground.
  bool tentative = false, waiting = false;
  if (gate_startup_history_) {
    using Action = temporal_obstacle::StartupHistory::Action;
    const auto action = startup_history_.observe(now,
        pose ? pose->getOrigin().x() : 0., pose ? pose->getOrigin().y() : 0.,
        pose ? tf2::getYaw(pose->getRotation()) : 0., pose && reliable);
    // When one classification is missing but TF is usable, still project
    // the short hard hold. Do not promote an incomplete scan to memory.
    waiting = action == Action::Wait;
    if (action == Action::Reseed) {
      RCLCPP_WARN(node_->get_logger(), "Startup pose changed, discarding %zu tentative obstacle keys",
          obstacle_memory_.size());
      obstacle_memory_.clear();
      rear_review_.clear();
    }
    if (action == Action::Confirm)
      RCLCPP_INFO(node_->get_logger(), "Startup history confirmed at %.6f", now * 1e-9);
    tentative = waiting || action == Action::Seed || action == Action::Reseed;
  }
  if (enable_rear_history_review_ && (!rear_input || now<=last_temporal_scan_))
    rear_review_.clear();
  const bool rewound = clock < last_temporal_clock_;
  if (rewound) {
    temporal_cells_.clear();
    if (!dynamic) obstacle_memory_.clear();
    last_temporal_scan_ = 0;
  }
  last_temporal_clock_ = clock;
  if (!pose || now <= 0 || age < -0.10 || now < last_temporal_scan_) {
    if (dynamic) suppress_unverified();
    return;
  }
  const auto oldest = std::max<int64_t>(1, std::max(clock, now) -
      static_cast<int64_t>(temporal_ground_window_sec_ * 1e9));
  if (now < oldest) {
    if (dynamic) suppress_unverified();
    return;
  }
  const int64_t obstacle_oldest = dynamic ? 1 : oldest;
  bool discontinuity = rewound;
  const auto oldest_hard = temporal_hard_window_sec_ > 0.0 ?
      std::max<int64_t>(1, std::max(clock, now) - static_cast<int64_t>(temporal_hard_window_sec_ * 1e9)) :
      std::max(clock, now) + 1;
  // A rejected initial pose must not shorten the normal hard hold. Only
  // these short-lived timestamps survive a provisional sequence restart.
  for (auto it = startup_hard_.begin(); it != startup_hard_.end();) {
    if (it->second < oldest_hard) it = startup_hard_.erase(it);
    else ++it;
  }
  const bool repeated = now == last_temporal_scan_;
  const double dt = (now - last_temporal_scan_) * 1e-9;
  if (last_temporal_scan_ > 0) {
    const double yaw_change = std::remainder(tf2::getYaw(pose->getRotation()) -
        tf2::getYaw(last_temporal_pose_.getRotation()), 2.0 * M_PI);
    // Trial envelope: 2 m/s translation, 1 rad/s yaw, plus pose noise.
    if ((pose->getOrigin() - last_temporal_pose_.getOrigin()).length() > 0.10 + 2.0 * dt ||
        std::abs(yaw_change) > 0.10 + dt) {
      temporal_cells_.clear();
      discontinuity = true;
      if (!dynamic) obstacle_memory_.clear();
    }
  }
  last_temporal_scan_ = now;
  last_temporal_pose_ = *pose;
  if (!dynamic) obstacle_memory_.expireLegacy(oldest);
  for (auto it = temporal_cells_.begin(); it != temporal_cells_.end();) {
    if (it->second.last_ground < oldest) it = temporal_cells_.erase(it);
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
  temporal_obstacle::Cells occupied;
  const auto block = [&](const Cell & cell, bool hard) {
    temporal_cells_.erase(cell);  // Never reuse terrain samples from before a hit.
    if (dynamic) occupied.insert(cell);
    return obstacle_memory_.hit(cell, now, hard, dynamic);
  };
  const auto remember_hard = [&](const grid_map::Index & i) {
    grid_map::Position p;
    local_map_.getPosition(i, p);
    // Store one world cell per measured hard cell. Expand only on lookup,
    // so consecutive projections do not widen a narrow obstacle twice.
    const auto key = world_key(p.x(), p.y());
    if (tentative && now >= oldest_hard) startup_hard_[key] = now;
    if (!waiting) block(key, true);
    if (rear_input) hard_sources.push_back({key,p.x(),p.y()});
  };
  if (!waiting) {
    for (const auto & cell : world_non_ground) {
      auto * entry = block(cell, false);
      if (entry && review)
        entry->obstacle.observe(now, obstacle_oldest, obstacle_bounds.at(cell), reliable);
    }
  }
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
  const bool trusted = !tentative && reliable && !repeated && !discontinuity;
  if (dynamic) {
    temporal_obstacle::Ground observed_ground;
    for (const auto & pair : ground_elevations) {
      const auto & z = pair.second;
      if (obstacle_memory_.find(pair.first))
        observed_ground.emplace(pair.first, temporal_obstacle::GroundObservation{
            z.count, z.min, z.max, z.low_cost});
    }
    const auto update = obstacle_memory_.advance(now, local_map_res_, occupied,
        observed_ground, trusted, static_cast<int64_t>(temporal_hard_window_sec_ * 1e9), terrain_height_dead_);
    RCLCPP_DEBUG(node_->get_logger(),
        "Obstacle memory pending=%zu moving=%zu released_dynamic=%zu released_reobserved=%zu sparse=%zu",
        obstacle_memory_.size(), update.moving, update.early, update.reobserved, update.sparse);
    if (obstacle_memory_.overflow())
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
          "Obstacle memory capacity reached, withholding low-cost cells");
    if (!trusted || obstacle_memory_.overflow()) suppress_unverified();
  }
  const bool permit_fill = !dynamic || (trusted && !obstacle_memory_.overflow());
  const bool track_rear = rear_input && !discontinuity && !repeated && !obstacle_memory_.overflow();
  if (enable_rear_history_review_) {
    if (track_rear) rear_review_.scan(now,*pose,rear_returns,hard_sources,obstacle_memory_,trusted);
    else rear_review_.clear();
  }
  if (permit_fill && fresh && ground && non_ground && !repeated) {
    for (const auto & cell : world_ground) {
      if (obstacle_memory_.find(cell)) continue;
      auto & e = temporal_cells_[cell];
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

  int excluded_neighbors = 0;
  int rear_retained = 0;
  int hard_count = 0, veto_count = 0, fill_count = 0, missing_count = 0;
  for (grid_map::GridMapIterator it(local_map_); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    local_map_.getPosition(*it, p);
    // The rear edge of a 0.905 m disk reaches the -1.05 m row at 0.30 m resolution.
    if (p.x() < (dynamic ? -1.2 : -0.8) || p.x() > 5.0 || std::abs(p.y()) > 2.0) continue;
    auto & cost = local_map_.at("traversability", *it);
    if (std::isfinite(cost) && cost >= 0.99) continue;
    bool hard = false, veto = false, excluded = false;
    Cell source;
    unsigned blockers = 0;
    // Only retain an existing low-cost static prior. No history-only fill,
    // current return, partial scan or fallback transform may use this exception.
    const bool can_review = reliable && !repeated && std::isfinite(cost) && cost >= 0.0f &&
        cost <= 0.50f && !std::isfinite(local_map_.at("elevation", *it));
    footprint(p, [&](const Cell & cell) {
      if (!startup_hard_.empty() && startup_hard_.count(cell)) {
        hard = true;
        veto = true;
      }
      const auto * found = obstacle_memory_.find(cell);
      if (!found) return;
      hard |= found->hard >= oldest_hard;
      const auto & e = *found;
      if (can_review && e.obstacle.last == e.blocked) {
        const auto c = *pose * tf2::Vector3(p.x(), p.y(), local_ground_z_);
        const temporal_obstacle::Footprint area{c.x(), c.y(), u.x(), u.y(), v.x(), v.y()};
        if (e.obstacle.neighborOnly(area, now, obstacle_oldest, e.hard, can_review)) {
          excluded = true;
          return;
        }
      }
      source = cell;
      ++blockers;
      veto = true;
    });
    // A single, separately verified neighbor may stop vetoing a pre-existing
    // static prior. Multiple blockers, the source itself and live hits win.
    if (veto && !hard && blockers==1 && track_rear && permit_fill && can_review && p.x()<0 &&
        rear_review_.retainPrior(p.x(),p.y(),world_key(p.x(),p.y()),source,*obstacle_memory_.find(source))) {
      ++rear_retained;
      continue;
    }
    // Keep live hard cells everywhere, but only replay historical hard cells
    // ahead of the vehicle origin. A rear observation still vetoes ground fill.
    if (hard && p.x() >= 0.0) {
      ++hard_count;
      front_obstacles.push_back(*it);
      continue;
    }
    if (veto) {
      ++veto_count;
      if (dynamic ? cost <= .50f : !std::isfinite(local_map_.at("elevation", *it)))
        cost = std::numeric_limits<float>::quiet_NaN();
      continue;
    }
    if (excluded) ++excluded_neighbors;
    if (p.x() < -0.8 || !permit_fill || !fresh || !ground || !non_ground || std::isfinite(cost)) continue;
    const auto center = temporal_cells_.find(world_key(p.x(), p.y()));
    if (center != temporal_cells_.end() && center->second.first_ground >= oldest &&
        center->second.last_ground < now) {
      ++fill_count;
      const auto & evidence = center->second;
      if (temporal_ground_kalman_fusion_ && evidence.ground_obs_count >= 2) {
        const double age_cell = std::max(0.0, (now - evidence.last_ground) * 1e-9);
        cost = local_terrain::kalmanTemporalCost(evidence.var_z, age_cell, temporal_ground_cost_,
            temporal_ground_std_dead_m_, terrain_height_dead_, terrain_height_lethal_);
      } else {
        cost = float(temporal_ground_cost_) / terrain_cost::lethal;
      }
    } else {
      ++missing_count;
    }
  }
  if (rear_retained)
    RCLCPP_DEBUG(node_->get_logger(), "Rear prior retained=%d stamp=%ld", rear_retained, long(now));
  RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
      "Temporal ground fresh=%d paired=%d filled=%d veto=%d hard=%d insufficient_history=%d excluded_neighbors=%d",
      int(fresh), int(ground && non_ground), fill_count, veto_count, hard_count, missing_count, excluded_neighbors);
}
