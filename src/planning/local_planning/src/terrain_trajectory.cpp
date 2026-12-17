#include "common/terrain_cost.hpp"
#include "lattice_planner/terrain_speed.hpp"
#include "lattice_planner/lattice_planner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <deque>
#include <limits>

bool Lattice::SlowCurveMotionAllowed(double cap, bool continuing) const
{
    // Measurement hysteresis only. Published limits never include this allowance.
    return !ins_gap_ && std::abs(state_now.u) <= cap + (continuing ? 0.005 : 1e-6) &&
        std::abs(state_now.w) <= W_MAX + (continuing ? 0.010 : 1e-6);
}

double Lattice::SlowCurveStartK(bool continuing)
{
    if (std::abs(state_now.u) >= 0.05f)
        return std::clamp(double(state_now.w) / state_now.u, -slow_curve_max_k_, slow_curve_max_k_);
    if (continuing && !previous_terrain_path_.empty()) {
        const int i = FindNearPoint(previous_terrain_path_, state_now);
        if (i >= 0) {
            const auto & p = previous_terrain_path_[i];
            if (std::hypot(p.x-state_now.x, p.y-state_now.y) <= 0.25 &&
                std::abs(std::remainder(p.phi-state_now.yaw, 2*M_PI)) <= 0.25 && std::isfinite(p.c))
                return std::clamp(double(p.c), -slow_curve_max_k_, slow_curve_max_k_);
        }
    }
    return 0.0;
}

Lattice::TerrainProfile Lattice::EvaluateTerrain(const std::vector<PathNode> & path, std::size_t first,
                                                  bool include_profile, bool slow_curve, bool continuing) const
{
    TerrainProfile invalid;
    invalid.cost = std::numeric_limits<double>::infinity();
    if (first + 1 >= path.size() || terrain_grid_.empty()) return invalid;
    const bool use_normals = enable_terrain_slope_constraints_ && has_terrain_normals_ &&
        std::abs((rclcpp::Time(map_stamp_) - rclcpp::Time(terrain_normal_stamp_)).seconds()) <= map_timeout_sec_;
    const auto * nx = use_normals ? &terrain_normal_map_.get("terrain_normal_x") : nullptr;
    const auto * ny = use_normals ? &terrain_normal_map_.get("terrain_normal_y") : nullptr;
    const auto * nz = use_normals ? &terrain_normal_map_.get("terrain_normal_z") : nullptr;
    struct Sample {
        double cost;
        double speed;
        double unknown_factor;
        double curvature;
        double clearance;
        double roll, uphill_pitch, downhill_pitch;
    };
    std::vector<Sample> samples;
    samples.reserve(path.size() - first);
    const double horizon = terrain_prediction_length_;
    const double radius_squared = OBS_DIS * OBS_DIS;
    const double extent = OBS_DIS + std::max(collision_circle_spacing, rear_collision_circle_spacing);
    const std::array<double, 3> circle_offsets{
        -static_cast<double>(rear_collision_circle_spacing), 0.0, static_cast<double>(collision_circle_spacing)};
    for (std::size_t i = first; i < path.size(); ++i) {
        const auto & p = path[i];
        if (!std::isfinite(p.x + p.y + p.s + p.phi)) return invalid;
        if (i > first + 1 && p.s - path[first].s > horizon) break;
        if (FootprintBlocked(p.x, p.y, p.phi)) return invalid;

        const double cos_phi = std::cos(p.phi);
        const double sin_phi = std::sin(p.phi);
        const int x0 = std::max(0, static_cast<int>(std::floor((p.x - extent - map_o_x) / map_res)));
        const int y0 = std::max(0, static_cast<int>(std::floor((p.y - extent - map_o_y) / map_res)));
        const int x1 = std::min(map_cols - 1, static_cast<int>(std::floor((p.x + extent - map_o_x) / map_res)));
        const int y1 = std::min(map_rows - 1, static_cast<int>(std::floor((p.y + extent - map_o_y) / map_res)));
        std::array<int, terrain_cost::soft_max + 1> histogram{};
        int known = 0;
        int unknown_cells = 0;
        for (int row = y0; row <= y1; ++row) {
            const double cell_y = map_o_y + row * map_res;
            for (int col = x0; col <= x1; ++col) {
                const double cell_x = map_o_x + col * map_res;
                bool overlaps = false;
                for (const double offset : circle_offsets) {
                    const double cx = p.x + offset * cos_phi;
                    const double cy = p.y + offset * sin_phi;
                    const double dist_x = std::max({cell_x - cx, cx - cell_x - map_res, 0.0});
                    const double dist_y = std::max({cell_y - cy, cy - cell_y - map_res, 0.0});
                    if (dist_x * dist_x + dist_y * dist_y <= radius_squared) {
                        overlaps = true;
                        break;
                    }
                }
                if (!overlaps) continue;
                const int cost = terrain_grid_[static_cast<std::size_t>(row) * map_cols + col];
                if (cost >= terrain_cost::hard_min) return invalid;
                if (cost == terrain_cost::unknown) {
                    ++unknown_cells;
                } else {
                    ++histogram[cost];
                    ++known;
                }
            }
        }
        const int total_cells = known + unknown_cells;
        const double unknown_ratio = total_cells > 0 ? double(unknown_cells) / total_cells : 1.0;
        const int tail_count = (known + 4) / 5;
        int total = 0;
        int remaining = tail_count;
        for (int cost = terrain_cost::soft_max; cost >= 0 && remaining > 0; --cost) {
            const int count = std::min(remaining, histogram[cost]);
            total += cost * count;
            remaining -= count;
        }
        const double terrain = tail_count > 0 ? double(total) / (tail_count * terrain_cost::soft_max) : 0.0;
        const std::size_t a = i == first ? first : i - 1;
        const std::size_t b = std::min(i + 1, path.size() - 1);
        const double ds = std::max(1e-4, double(path[b].s - path[a].s));
        const double turn = std::remainder(path[b].phi - path[a].phi, 2.0 * M_PI);
        const bool analytic = UseFrenetTerrainMode() && !start_turn_active_;
        const double signed_curvature = analytic ? p.c : turn / ds;
        if (!std::isfinite(signed_curvature)) return invalid;
        const double curvature = std::abs(signed_curvature);
        const double grip = 1.0 - terrain_speed_reduction_ * terrain;
        const double terrain_cap = terrain_cruise_speed_ * terrain_speed::longitudinalFactor(
            terrain, terrain_speed_reduction_, terrain_speed_concavity_);
        double roll = 0.0, uphill_pitch = 0.0, downhill_pitch = 0.0;
        double slope_cap = terrain_cruise_speed_, lateral_acc = terrain_max_lateral_acceleration_ * grip;
        if (use_normals) {
            bool has_sample = false;
            for (const double offset : circle_offsets) {
                grid_map::Index index;
                if (!terrain_normal_map_.getIndex({p.x + offset * cos_phi, p.y + offset * sin_phi}, index)) continue;
                const int row = index(0), col = index(1);
                double r, pitch;
                if (!terrain_slope::computeDirectionalRollPitch((*nx)(row, col), (*ny)(row, col),
                        (*nz)(row, col), p.phi, r, pitch)) continue;
                has_sample = true;
                if (std::abs(r) > std::abs(roll)) roll = r;
                uphill_pitch = std::max(uphill_pitch, pitch);
                downhill_pitch = std::min(downhill_pitch, pitch);
            }
            if (has_sample && (uphill_pitch > terrain_slope_params_.max_pitch_rad ||
                !terrain_slope::applySlopeSpeedLimits(roll, downhill_pitch, terrain_slope_params_,
                    terrain_cruise_speed_, terrain_unknown_speed_, terrain_max_lateral_acceleration_,
                    grip, slope_cap, lateral_acc))) return invalid;
        }
        double limit = std::min({terrain_cap, slope_cap,
            std::sqrt(lateral_acc / std::max(curvature, 1e-4))});
        if (analytic) limit = std::min(limit, double(W_MAX) / std::max(curvature, 1e-4));
        double unknown_factor = 0.0;
        if (unknown_cells > 0 || total_cells == 0) {
            if (terrain_unknown_fraction_threshold_ <= 0.0 || known == 0 ||
                unknown_ratio >= terrain_unknown_fraction_threshold_) {
                limit = std::min(limit, terrain_unknown_speed_);
                unknown_factor = 1.0;
            } else {
                const double alpha = unknown_ratio / terrain_unknown_fraction_threshold_;
                const double blended = terrain_cap * (1.0 - alpha) + terrain_unknown_speed_ * alpha;
                limit = std::min(limit, blended);
                unknown_factor = alpha;
            }
        }
        if (terrain_optimal_speed_allocation_ && terrain > 0.15 &&
            terrain_time_weight_ > 0.0 && terrain_risk_weight_ > 0.0) {
            limit = std::min(limit, std::cbrt(terrain_time_weight_ * terrain_cruise_speed_ *
                terrain_cruise_speed_ / (2.0 * terrain_risk_weight_ * terrain)));
        }
        double clearance = std::numeric_limits<double>::infinity();
        if (terrain_clearance_weight_ > 0.0) {
            for (const double offset : circle_offsets) {
                const double cx = p.x + offset * cos_phi;
                const double cy = p.y + offset * sin_phi;
                const int col = static_cast<int>(std::floor((cx - map_o_x) / map_res));
                const int row = map_rows - 1 - static_cast<int>(std::floor((cy - map_o_y) / map_res));
                if (row < 0 || row >= map_rows || col < 0 || col >= map_cols) return invalid;
                clearance = std::min(clearance, double(image_dis.at<float>(row, col) * map_res - OBS_DIS));
            }
        }
        samples.push_back({terrain, limit, unknown_factor, signed_curvature, clearance,
                           roll, uphill_pitch, downhill_pitch});
    }
    if (samples.size() < 2) return invalid;
    double speed_cap = 0.0;
    double accel_cap = std::numeric_limits<double>::infinity();
    if (slow_curve) {
        // Keep the full recovery at low speed, including the path beyond the
        // preview horizon. Use physical arc length, not the Frenet station.
        double peak = 0, derivative = 0;
        for (std::size_t i = 0; i < path.size(); ++i) {
            if (!std::isfinite(path[i].c)) return invalid;
            peak = std::max(peak, std::abs(double(path[i].c)));
            if (!i) continue;
            const double ds = path[i].s - path[i-1].s;
            if (!std::isfinite(ds) || ds <= 1e-6) return invalid;
            derivative = std::max(derivative, std::abs(path[i].c - path[i-1].c) / ds);
        }
        if (peak > slow_curve_max_k_ + 1e-4 || derivative > slow_curve_max_dk_ + 1e-3) return invalid;
        const auto limits = frenet_lattice::SlowCurveLimits(peak, derivative, slow_curve_speed_,
                                                           W_MAX, slow_curve_yaw_accel_);
        if (!(limits.speed > 0) || !SlowCurveMotionAllowed(limits.speed, continuing)) return invalid;
        for (auto & sample : samples) sample.speed = std::min(sample.speed, limits.speed);
        speed_cap = limits.speed;
        accel_cap = std::min({limits.acceleration, terrain_acceleration_, terrain_deceleration_});
    }
    const auto acceleration = [&](std::size_t i) {
        return std::min(accel_cap, use_normals ? terrain_slope::effectiveAcceleration(terrain_acceleration_,
            samples[i].uphill_pitch, terrain_slope_params_.climb_ref_mps2) : terrain_acceleration_);
    };
    const auto accelerated = [&](std::size_t i, double v, double ds) {
        // A slow profile carries a ceiling. At station zero the tracker ramps
        // from its last command even when measured speed remains zero.
        if (slow_curve && i == 0) return samples.front().speed;
        return std::sqrt(v*v + 2.0*acceleration(i)*ds);
    };
    const rclcpp::Time map_time(map_stamp_);
    const double map_age = map_time.nanoseconds() > 0 ?
        std::clamp((node_->now() - map_time).seconds(), 0.0, map_timeout_sec_) : 0.0;
    const double total_delay = terrain_reaction_time_ + map_age;
    const double delay_distance = std::max(0.0f, state_now.u) * total_delay;
    if (terrain_envelope_delay_preview_ && total_delay > 0.0) {
        const double start_distance = std::max(double(std::hypot(path[first].x, path[first].y)),
            UseFrenetTerrainMode() && !start_turn_active_ ? 0.10 : 0.0);
        double env_speed = std::max(0.0f, state_now.u);
        std::vector<double> delayed_limits;
        delayed_limits.reserve(samples.size());
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const double ds = i == 0 ? std::max(start_distance, env_speed / RATE) :
                path[first + i].s - path[first + i - 1].s;
            env_speed = std::min(samples[i].speed, accelerated(i, env_speed, ds));
            const double station = path[first + i].s;
            const double end_station = station + env_speed * total_delay;
            double limit = samples[i].speed;
            for (std::size_t j = i + 1; j < samples.size() && path[first + j].s <= end_station; ++j)
                limit = std::min(limit, samples[j].speed);
            delayed_limits.push_back(limit);
        }
        for (std::size_t i = 0; i < samples.size(); ++i) samples[i].speed = delayed_limits[i];
    } else if (delay_distance > 0.0) {
        std::deque<std::size_t> minimum;
        std::vector<double> delayed_limits;
        delayed_limits.reserve(samples.size());
        std::size_t next = 0;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            while (!minimum.empty() && minimum.front() < i) minimum.pop_front();
            while (next < samples.size() && path[first + next].s - path[first + i].s <= delay_distance) {
                while (!minimum.empty() && samples[minimum.back()].speed >= samples[next].speed)
                    minimum.pop_back();
                minimum.push_back(next++);
            }
            delayed_limits.push_back(samples[minimum.front()].speed);
        }
        for (std::size_t i = 0; i < samples.size(); ++i) samples[i].speed = delayed_limits[i];
    }
    // Ordinary Frenet paths retain their initial prediction step. For slow
    // paths delay preview and backward braking can still reduce the first cap.
    const double start_distance = std::max(double(std::hypot(path[first].x, path[first].y)),
        UseFrenetTerrainMode() && !start_turn_active_ ? 0.10 : 0.0);
    double speed = std::max(0.0f, state_now.u);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const double ds = i == 0 ? std::max(start_distance, speed / RATE) :
            path[first + i].s - path[first + i - 1].s;
        samples[i].speed = std::min(samples[i].speed, accelerated(i, speed, ds));
        speed = samples[i].speed;
    }
    for (std::size_t i = samples.size() - 1; i > 0; --i) {
        const double ds = path[first + i].s - path[first + i - 1].s;
        speed = samples[i].speed;
        const double deceleration = std::min(accel_cap, use_normals ? terrain_slope::effectiveDeceleration(terrain_deceleration_,
            std::min(samples[i].downhill_pitch, samples[i - 1].downhill_pitch),
            terrain_slope_params_.brake_ref_mps2) : terrain_deceleration_);
        samples[i - 1].speed = std::min(samples[i - 1].speed,
            std::sqrt(speed * speed + 2.0 * deceleration * ds));
    }
    double score = 0.0;
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const auto & s = samples[i];
        const double ds = path[first + i].s - path[first + i - 1].s;
        const double rate = s.speed / terrain_cruise_speed_;
        score += ds * (terrain_time_weight_ / std::max(s.speed, 0.05) +
            terrain_risk_weight_ * s.cost * rate * rate + terrain_unknown_weight_ * s.unknown_factor * rate);
        if (terrain_clearance_weight_ > 0.0 && s.clearance < terrain_clearance_margin_) {
            const double ratio = (terrain_clearance_margin_ - std::max(0.0, s.clearance)) /
                terrain_clearance_margin_;
            score += ds * terrain_clearance_weight_ * ratio * ratio;
        }
        if (terrain_curvature_weight_ > 0.0)
            score += ds * terrain_curvature_weight_ * s.curvature * s.curvature;
        if (use_normals) {
            const double roll_ratio = s.roll / terrain_slope_params_.max_roll_rad;
            const double pitch_ratio = std::max(s.uphill_pitch, -s.downhill_pitch) / terrain_slope_params_.max_pitch_rad;
            score += ds * (terrain_roll_weight_ * roll_ratio * roll_ratio +
                           terrain_pitch_weight_ * pitch_ratio * pitch_ratio);
        }
    }
    TerrainProfile profile;
    profile.speed = samples.front().speed;
    profile.cost = score;
    if (slow_curve) {
        profile.speed_cap = speed_cap;
        profile.acceleration_cap = acceleration(0);
    }
    if (include_profile) {
        profile.s.reserve(samples.size());
        profile.speeds.reserve(samples.size());
        profile.curvatures.reserve(samples.size());
        for (std::size_t i = 0; i < samples.size(); ++i) {
            profile.s.push_back(path[first + i].s - path[first].s);
            profile.speeds.push_back(samples[i].speed);
            profile.curvatures.push_back(samples[i].curvature);
        }
    }
    return profile;
}

namespace
{
PathNode PointAtStation(const std::vector<PathNode> & path, float station)
{
    const auto next = std::lower_bound(path.begin(), path.end(), station,
        [](const PathNode & p, float s) { return p.s < s; });
    if (next == path.begin()) return path.front();
    if (next == path.end()) return path.back();
    const auto & a = *(next - 1);
    const auto & b = *next;
    const float t = (station - a.s) / (b.s - a.s);
    PathNode point;
    point.x = a.x + t * (b.x - a.x);
    point.y = a.y + t * (b.y - a.y);
    point.phi = a.phi + t * std::remainder(b.phi - a.phi, 2.0 * M_PI);
    point.s = station;
    point.c = a.c + t * (b.c - a.c);
    return point;
}

double ComputePathDeviationL2(const std::vector<PathNode> & candidate,
                              const std::vector<PathNode> & previous)
{
    if (candidate.size() < 2 || previous.size() < 2) return 0.0;
    const float length = std::min(candidate.back().s, previous.back().s);
    const int count = std::min<int>(20, candidate.size());
    const auto distance = [](const PathNode & a, const PathNode & b) {
        return std::hypot(a.x - b.x, a.y - b.y);
    };
    std::size_t nearest = 0;
    for (std::size_t j = 1; j < previous.size(); ++j) {
        if (distance(candidate.front(), previous[j]) < distance(candidate.front(), previous[nearest]))
            nearest = j;
    }
    double total = 0.0;
    for (int i = 0; i < count; ++i) {
        const auto point = PointAtStation(candidate, length * i / (count - 1));
        auto best = distance(point, previous[nearest]);
        while (nearest + 1 < previous.size()) {
            const auto next = distance(point, previous[nearest + 1]);
            if (next >= best) break;
            best = next;
            ++nearest;
        }
        total += best;
    }
    return total / count;
}
}

bool Lattice::ComputeStitchPlan(VehState & plan_start, std::vector<PathNode> & prefix,
                                double * stitch_kappa) const
{
    const auto & previous = previous_terrain_path_;
    if (!enable_trajectory_stitching_ || !enable_terrain_trajectory_ || start_turn_active_ ||
        ins_gap_ || front_obstacle_rearm_after_.nanoseconds() != 0 || previous.size() < 2) return false;
    const auto distance = [&](const PathNode & p) { return std::hypot(p.x - state_now.x, p.y - state_now.y); };
    const auto near = std::min_element(previous.begin(), previous.end(),
        [&](const auto & a, const auto & b) { return distance(a) < distance(b); });
    if (distance(*near) > 0.25f || std::abs(std::remainder(near->phi - state_now.yaw, 2.0 * M_PI)) > 0.25)
        return false;
    const float station = near->s + std::max(0.0f, state_now.u) / RATE;
    if (station <= near->s + 0.02f || station >= previous.back().s - 0.5f) return false;
    const auto end = std::lower_bound(near, previous.end(), station,
        [](const PathNode & p, float s) { return p.s < s; });
    prefix.assign(near, end);
    const auto anchor = PointAtStation(previous, station);
    if (std::hypot(anchor.x - prefix.back().x, anchor.y - prefix.back().y) <= 1e-4f)
        prefix.back() = anchor;
    else
        prefix.push_back(anchor);
    for (auto & p : prefix) p.s -= near->s;
    if (!StartTurnSweepClear(prefix, 0)) {
        prefix.clear();
        return false;
    }
    plan_start = state_now;
    plan_start.x = anchor.x;
    plan_start.y = anchor.y;
    plan_start.yaw = anchor.phi;
    if (stitch_kappa) *stitch_kappa = anchor.c;
    return true;
}

bool Lattice::SelectTerrainTrajectory()
{
    const int previous = path_local_index;
    std::vector<PathNode> best_path;
    std::vector<PathNode> best_vehicle_path;
    double best_score = std::numeric_limits<double>::infinity();
    int best_index = OFFSET_NUM;
    const int start = FindNearPoint(path_local, state_now);
    const double start_station = start >= 0 ? path_local[start].s : 0.0;
    const double remaining = !path_local.empty() ? path_local.back().s - start_station : 0.0;
    const double comparison_distance = std::min(remaining, terrain_prediction_length_);
    // For an offset d, the length of a parallel curve is ds - d*d(heading).
    // Accumulate each heading change on the reference only once per cycle.
    std::vector<double> heading_change(path_local.size(), 0.0);
    for (std::size_t j = 1; j < path_local.size(); ++j)
        heading_change[j] = heading_change[j - 1] +
            std::remainder(path_local[j].phi - path_local[j - 1].phi, 2.0 * M_PI);
    bool best_covers_horizon = false;
    std::vector<PathNode> prev_path, prev_vehicle_path, prefix;
    double prev_score = std::numeric_limits<double>::infinity();
    bool prev_covers = false;
    VehState plan_start;
    const bool stitch = ComputeStitchPlan(plan_start, prefix);
    int short_paths = 0, insufficient_progress = 0, terrain_rejections = 0;
    const auto try_select = [&](bool use_stitch) {
        for (int i = 0; i < static_cast<int>(LocalPathCluster.size()); ++i) {
            TrackByArcLength(LocalPathCluster[i], use_stitch ? &plan_start : nullptr);
            if (path_pdt.size() < 2) { ++short_paths; continue; }
            if (use_stitch) {
                if (std::hypot(path_pdt.front().x - prefix.back().x,
                               path_pdt.front().y - prefix.back().y) <= 1e-4f)
                    path_pdt.erase(path_pdt.begin());
                path_pdt.insert(path_pdt.begin(), prefix.begin(), prefix.end());
                path_pdt.front().s = 0.0f;
                for (std::size_t j = 1; j < path_pdt.size(); ++j) {
                    path_pdt[j].s = path_pdt[j - 1].s + std::hypot(path_pdt[j].x - path_pdt[j - 1].x,
                                                                 path_pdt[j].y - path_pdt[j - 1].y);
                }
            }
            auto end_pose = state_now;
            end_pose.x = path_pdt.back().x;
            end_pose.y = path_pdt.back().y;
            const auto end = FindNearPoint(path_local, end_pose);
            const double minimum_progress = std::max(0.0,
                std::min(remaining, 0.9 * terrain_prediction_length_) - 0.5);
            // A candidate must cover the upcoming route before travel-time scores
            // are comparable. Otherwise a slow spiral can avoid seeing the band
            // ahead and win simply by staying away from the reference.
            if (start < 0 || end < start) { ++insufficient_progress; continue; }
            const double advance = path_local[end].s - start_station;
            bool covers_horizon = advance >= minimum_progress;
            if (!covers_horizon) {
                const auto & ref = path_local[end];
                const double lateral = -(end_pose.x - ref.x) * std::sin(ref.phi) +
                                        (end_pose.y - ref.y) * std::cos(ref.phi);
                const double requested = (OFFSET_NUM - i) * OFFSET_DIS;
                const double offset_reached = std::clamp(lateral, std::min(0.0, requested), std::max(0.0, requested));
                const double outside_arc = -offset_reached * (heading_change[end] - heading_change[start]);
                covers_horizon = advance > 0.0 && advance + outside_arc >= minimum_progress;
                // A wide detour can spend part of its arc reaching the offset. Keep
                // a shorter alternative only if it progresses along the route and
                // finishes facing forward. Any feasible full-horizon path wins.
                if ((!covers_horizon && (best_covers_horizon || advance < map_res)) ||
                    std::cos(path_pdt.back().phi - ref.phi) <= 0.0) {
                    ++insufficient_progress;
                    continue;
                }
                if (!covers_horizon) {
                    int furthest = start;
                    bool backtracks = false;
                    for (std::size_t j = 0; j < path_pdt.size(); ++j) {
                        auto sample = state_now;
                        sample.x = path_pdt[j].x;
                        sample.y = path_pdt[j].y;
                        const int index = FindNearPoint(path_local, sample);
                        if (index < 0 || path_local[index].s + map_res < path_local[furthest].s) {
                            backtracks = true;
                            break;
                        }
                        furthest = std::max(furthest, index);
                    }
                    if (backtracks) { ++insufficient_progress; continue; }
                }
            }
            PathWorld2Veh(path_pdt, path_pdt_veh);
            const auto profile = EvaluateTerrain(path_pdt_veh, 0);
            if (profile.speed <= 0.0) { ++terrain_rejections; continue; }
            const double offset = (i - OFFSET_NUM) * OFFSET_DIS;
            const double change = (i - previous) * OFFSET_DIS;
            const double comparable_cost = profile.cost *
                std::max(0.1, comparison_distance) / std::max(0.1, advance);
            double score = comparable_cost + terrain_offset_weight_ * std::abs(offset) +
                (have_terrain_offset_ ? terrain_switch_weight_ * std::abs(change) : 0.0);
            if (terrain_consistency_weight_ > 0.0)
                score += terrain_consistency_weight_ * ComputePathDeviationL2(path_pdt, previous_terrain_path_);
            if (terrain_switch_hysteresis_ > 0.0 && have_terrain_offset_ && i == previous) {
                prev_path = path_pdt;
                prev_vehicle_path = path_pdt_veh;
                prev_score = score;
                prev_covers = covers_horizon;
            }
            if ((covers_horizon && !best_covers_horizon) || score < best_score) {
                best_covers_horizon = covers_horizon;
                best_score = score;
                best_index = i;
                best_path.swap(path_pdt);
                best_vehicle_path.swap(path_pdt_veh);
            }
        }
    };
    try_select(stitch);
    if (best_path.empty() && stitch) try_select(false);
    if (best_index != previous && !prev_path.empty() && prev_covers == best_covers_horizon &&
        best_score >= prev_score * (1.0 - terrain_switch_hysteresis_)) {
        best_index = previous;
        best_path.swap(prev_path);
        best_vehicle_path.swap(prev_vehicle_path);
    }
    path_pdt.swap(best_path);
    path_pdt_veh.swap(best_vehicle_path);
    if (path_pdt.empty()) {
        previous_terrain_path_.clear();
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
            "Terrain rejected candidates: short=%d progress=%d footprint_or_profile=%d stitched=%d",
            short_paths, insufficient_progress, terrain_rejections, stitch);
        return false;
    }
    path_local_index = best_index;
    have_terrain_offset_ = true;
    if (enable_trajectory_stitching_ || terrain_consistency_weight_ > 0.0)
        previous_terrain_path_ = path_pdt;
    return true;
}

bool Lattice::PublishSpeedLimitedPath()
{
    if (!terrain_trajectory_pub_) return !slow_curve_active_;
    common::msg::SpeedLimitedPath msg;
    msg.path = path_pdt_msg;
    msg.map_stamp = map_stamp_;
    TerrainProfile profile;
    int near = -1;
    if (!msg.path.poses.empty()) {
        near = FindNearPoint(path_pdt, state_now);
        if (near >= 0 && static_cast<std::size_t>(near) + 1 < path_pdt_veh.size())
            profile = EvaluateTerrain(path_pdt_veh, near, bool(terrain_profiled_trajectory_pub_), slow_curve_active_, slow_curve_active_);
        if (!(profile.speed > 0.0)) {
            if (slow_curve_active_) return false;
            msg.path.poses.clear();
        }
    }
    msg.target_speed_mps = profile.speed;
    if (slow_curve_active_ && (!curve_trajectory_pub_ || !terrain_profiled_trajectory_pub_ ||
        msg.path.poses.empty())) return false;
    if (!slow_curve_active_) terrain_trajectory_pub_->publish(msg);
    if (!terrain_profiled_trajectory_pub_) return true;

    common::msg::SpeedProfiledPath profiled;
    profiled.path = std::move(msg.path);
    profiled.map_stamp = msg.map_stamp;
    profiled.target_speed_mps = msg.target_speed_mps;
    if (!profiled.path.poses.empty()) {
        const auto size = profiled.path.poses.size();
        profiled.profile_s.reserve(size);
        profiled.profile_speeds_mps.reserve(size);
        profiled.profile_curvatures.reserve(size);
        double station = 0.0;
        std::size_t index = 0;
        for (std::size_t i = 0; i < size; ++i) {
            if (i != 0) {
                const auto & a = profiled.path.poses[i - 1].pose.position;
                const auto & b = profiled.path.poses[i].pose.position;
                station += std::hypot(b.x - a.x, b.y - a.y);
            }
            const float sample = std::clamp(static_cast<float>(station - path_pdt[near].s),
                                            profile.s.front(), profile.s.back());
            while (index + 1 < profile.s.size() && profile.s[index + 1] <= sample) ++index;
            const auto next = std::min(index + 1, profile.s.size() - 1);
            const float t = next == index ? 0.0f : (sample - profile.s[index]) / (profile.s[next] - profile.s[index]);
            profiled.profile_s.push_back(static_cast<float>(station));
            profiled.profile_speeds_mps.push_back(profile.speeds[index] + t * (profile.speeds[next] - profile.speeds[index]));
            profiled.profile_curvatures.push_back(profile.curvatures[index] + t * (profile.curvatures[next] - profile.curvatures[index]));
        }
    }
    if (curve_trajectory_pub_) {
        common::msg::CurveProfiledPath curve;
        curve.slow_curve = slow_curve_active_;
        if (slow_curve_active_) {
            curve.speed_cap_mps = profile.speed_cap;
            curve.acceleration_cap_mps2 = profile.acceleration_cap;
            curve.yaw_rate_cap_radps = W_MAX;
            curve.yaw_acceleration_cap_radps2 = slow_curve_yaw_accel_;
            // Legacy command consumers cannot enforce this profile. Send a
            // stamped stop on each old input, even on the first slow cycle.
            msg.path.header = profiled.path.header;
            msg.path.poses.clear();
            msg.target_speed_mps = 0;
            terrain_trajectory_pub_->publish(msg);
            common::msg::SpeedProfiledPath stop;
            stop.path.header = msg.path.header;
            stop.map_stamp = msg.map_stamp;
            terrain_profiled_trajectory_pub_->publish(stop);
        }
        curve.trajectory = std::move(profiled);
        curve_trajectory_pub_->publish(curve);
        if (!slow_curve_active_) terrain_profiled_trajectory_pub_->publish(curve.trajectory);
    } else {
        terrain_profiled_trajectory_pub_->publish(profiled);
    }
    return true;
}

frenet_lattice::EdgeEval Lattice::EvaluateFrenetEdgeQuick(
    const std::vector<frenet_lattice::CartesianPoint> & seg, double target_l, bool is_layer2) const
{
    if (seg.size() < 2 || terrain_grid_.empty() || map_res <= 0) return {};
    const bool use_normals = enable_terrain_slope_constraints_ && has_terrain_normals_ &&
        std::abs((rclcpp::Time(map_stamp_) - rclcpp::Time(terrain_normal_stamp_)).seconds()) <= map_timeout_sec_;
    const auto * nx = use_normals ? &terrain_normal_map_.get("terrain_normal_x") : nullptr;
    const auto * ny = use_normals ? &terrain_normal_map_.get("terrain_normal_y") : nullptr;
    const auto * nz = use_normals ? &terrain_normal_map_.get("terrain_normal_z") : nullptr;
    const double cyaw = std::cos(state_now.yaw), syaw = std::sin(state_now.yaw);
    const double radius_sq = OBS_DIS * OBS_DIS;
    const std::array<double, 3> offsets{-rear_collision_circle_spacing, 0.0, collision_circle_spacing};
    double score = terrain_offset_weight_ * (is_layer2 ? 0.65 : 0.35) * std::abs(target_l);
    for (std::size_t i = 0; i < seg.size(); ++i) {
        const auto & p = seg[i];
        const double dx0 = p.x - state_now.x, dy0 = p.y - state_now.y;
        const double x = cyaw * dx0 + syaw * dy0, y = -syaw * dx0 + cyaw * dy0;
        const double yaw = p.yaw - state_now.yaw;
        if (FootprintBlocked(x, y, yaw)) return {};
        const double cs = std::cos(yaw), sn = std::sin(yaw);
        int soft = 0, count = 0, unknown = 0;
        double clearance = std::numeric_limits<double>::infinity();
        double roll = 0, pitch = 0;
        for (const auto offset : offsets) {
            const double cx = x + offset * cs, cy = y + offset * sn;
            const auto start_col = static_cast<int>(std::floor((cx - OBS_DIS - map_o_x) / map_res));
            const auto start_row = static_cast<int>(std::floor((cy - OBS_DIS - map_o_y) / map_res));
            const auto end_col = static_cast<int>(std::floor((cx + OBS_DIS - map_o_x) / map_res));
            const auto end_row = static_cast<int>(std::floor((cy + OBS_DIS - map_o_y) / map_res));
            if (start_col < 0 || start_row < 0 || end_col >= map_cols || end_row >= map_rows) return {};
            for (int row = start_row; row <= end_row; ++row) {
                const double y0 = map_o_y + row * map_res;
                const double dy = std::max({y0 - cy, cy - y0 - map_res, 0.0});
                for (int col = start_col; col <= end_col; ++col) {
                    const double x0 = map_o_x + col * map_res;
                    const double dx = std::max({x0 - cx, cx - x0 - map_res, 0.0});
                    if (dx * dx + dy * dy > radius_sq) continue;
                    const int cost = terrain_grid_[static_cast<std::size_t>(row) * map_cols + col];
                    if (cost >= terrain_cost::hard_min) return {};
                    ++count;
                    if (cost == terrain_cost::unknown) ++unknown;
                    else soft = std::max(soft, cost);
                }
            }
            const int col = static_cast<int>(std::floor((cx - map_o_x) / map_res));
            const int row = map_rows - 1 - static_cast<int>(std::floor((cy - map_o_y) / map_res));
            clearance = std::min(clearance, double(image_dis.at<float>(row, col)) * map_res - OBS_DIS);
            if (use_normals) {
                grid_map::Index index;
                double r, t;
                if (terrain_normal_map_.getIndex({cx, cy}, index) &&
                    terrain_slope::computeDirectionalRollPitch((*nx)(index(0), index(1)),
                        (*ny)(index(0), index(1)), (*nz)(index(0), index(1)), yaw, r, t)) {
                    if (std::abs(r) > terrain_slope_params_.max_roll_rad ||
                        std::abs(t) > terrain_slope_params_.max_pitch_rad) return {};
                    roll = std::max(roll, std::abs(r));
                    pitch = std::max(pitch, std::abs(t));
                }
            }
        }
        if (i == 0) continue;
        const double ds = std::hypot(p.x - seg[i-1].x, p.y - seg[i-1].y);
        const double close = std::clamp(1.0 - clearance / terrain_clearance_margin_, 0.0, 1.0);
        const double risk = double(soft) / terrain_cost::soft_max;
        score += ds * (terrain_risk_weight_ * risk +
            terrain_unknown_weight_ * (count ? double(unknown) / count : 1.0) +
            terrain_clearance_weight_ * close * close + terrain_curvature_weight_ * p.kappa * p.kappa +
            terrain_roll_weight_ * std::pow(roll / terrain_slope_params_.max_roll_rad, 2) +
            terrain_pitch_weight_ * std::pow(pitch / terrain_slope_params_.max_pitch_rad, 2));
    }
    return {std::isfinite(score), score};
}

void Lattice::FrenetWorldToVehicle(std::vector<PathNode> & world, std::vector<PathNode> & vehicle)
{
    PathWorld2Veh(world, vehicle);
    for (std::size_t i=0; i<vehicle.size(); ++i) {
        vehicle[i].s = world[i].s;
        vehicle[i].phi = std::remainder(world[i].phi-state_now.yaw, 2*M_PI);
    }
}

// After a failed refit, recheck the unconsumed path against the latest grid.
// Keep the original stations in previous_terrain_path_ so the bound cannot roll.
bool Lattice::TryContinueSlowCurve(double start_k)
{
    if (front_obstacle_rearm_after_.nanoseconds() != 0 || !SlowCurveMotionAllowed(slow_curve_speed_, true))
        return false;
    const int index = FindNearPoint(previous_terrain_path_, state_now);
    if (index < 0) return false;
    const auto & near = previous_terrain_path_[index];
    const double remaining = previous_terrain_path_.back().s - near.s;
    if (!(near.s <= 0.5 && remaining >= 0.5 && remaining <= terrain_prediction_length_ &&
          std::hypot(near.x-state_now.x, near.y-state_now.y) <= 0.08 &&
          std::abs(std::remainder(near.phi-state_now.yaw, 2*M_PI)) <= 0.10 &&
          std::abs(near.c-start_k) <= 0.25)) return false;
    std::vector<PathNode> tail(previous_terrain_path_.begin()+index, previous_terrain_path_.end());
    for (auto & point : tail) point.s -= near.s;
    if (!StartTurnSweepClear(tail, 0, true)) return false;
    std::vector<PathNode> veh;
    FrenetWorldToVehicle(tail, veh);
    if (!(EvaluateTerrain(veh, 0, false, true, true).speed > 0.0)) return false;
    path_pdt = std::move(tail);
    path_pdt_veh = std::move(veh);
    slow_curve_active_ = true;
    return true;
}

bool Lattice::SelectFrenetTrajectory()
{
    const auto started = std::chrono::steady_clock::now();
    const bool continuing = enable_slow_curve_retry_ && slow_curve_active_;
    slow_curve_active_ = false;
    path_pdt.clear();
    path_pdt_veh.clear();
    selected_frenet_ref_.clear();
    LocalPathCluster_msg.poses.clear();
    if (path_local.size() < 2) return false;
    const auto & a = path_local[0];
    const auto & b = path_local[1];
    const double lead = std::hypot(b.x - a.x, b.y - a.y);
    std::vector<frenet_lattice::Point2D> points;
    points.reserve(path_local.size() + 1);
    if (lead > 1e-4) points.push_back({a.x - 1.5 * (b.x - a.x) / lead, a.y - 1.5 * (b.y - a.y) / lead});
    for (const auto & p : path_local) points.push_back({p.x, p.y});
    frenet_lattice::ReferenceLine ref;
    if (!ref.Build(points)) return false;
    const bool reaches_goal = !path_ref.empty() && path_local.back().x == path_ref.back().x &&
        path_local.back().y == path_ref.back().y;
    VehState stitch_pose;
    std::vector<PathNode> prefix;
    double stitched_k = 0;
    // Never promote a recovery prefix into a normal-speed candidate.
    const bool stitch = !continuing && ComputeStitchPlan(stitch_pose, prefix, &stitched_k);
    const double raw_k = continuing ? SlowCurveStartK(true) : std::abs(state_now.u) >= 0.20f ?
        std::clamp(double(state_now.w) / state_now.u, -0.8, 0.8) : 0.0;
    struct Choice {
        std::vector<PathNode> map, veh;
        double l1{}, l2{}, cost{std::numeric_limits<double>::infinity()};
    } best, prior;
    std::size_t geometry_rejected = 0, map_rejected = 0, final_rejected = 0;
    const auto select = [&](const VehState & origin, double start_k, bool use_stitch,
                            const frenet_lattice::PlanConfig & cfg, bool slow) {
        frenet_lattice::RefPoint start;
        if (!ref.Project(origin.x, origin.y, start)) return;
        const double horizon = std::min(ref.length() - start.s, frenet_cfg_.layer2_length_m);
        const auto plan = frenet_lattice::PlanTwoLayer(ref, origin.x, origin.y, origin.yaw, start_k,
            cfg, [&](const auto & edge, double offset, bool second) {
                if (reaches_goal && std::abs(edge.back().s - ref.length()) < 1e-6 &&
                    (std::abs(offset) > 1e-6 || (slow && std::abs(edge.back().l) > 0.01)))
                    return frenet_lattice::EdgeEval{};
                return EvaluateFrenetEdgeQuick(edge, offset, second);
            }, have_terrain_offset_, prev_frenet_l1_, prev_frenet_l2_);
        geometry_rejected += plan.pruned_geom;
        map_rejected += plan.pruned_eval;
        for (const auto & cand : plan.candidates) {
            if (cand.points.size() < 2 || std::hypot(cand.points.front().x - origin.x,
                cand.points.front().y - origin.y) > 0.05) continue;
            Choice c;
            if (use_stitch) c.map = prefix;
            const auto begin = use_stitch && !prefix.empty() &&
                std::hypot(cand.points.front().x - prefix.back().x, cand.points.front().y - prefix.back().y) <= 0.03 ? 1u : 0u;
            c.map.reserve(c.map.size() + cand.points.size() - begin);
            for (std::size_t i = begin; i < cand.points.size(); ++i) {
                const auto & p = cand.points[i];
                c.map.push_back({float(p.x), float(p.y), 0.f, float(p.yaw), float(p.kappa)});
            }
            c.map.front().s = 0;
            for (std::size_t i = 1; i < c.map.size(); ++i) {
                c.map[i].s = c.map[i-1].s + std::hypot(c.map[i].x - c.map[i-1].x, c.map[i].y - c.map[i-1].y);
            }
            if (!StartTurnSweepClear(c.map, 0, slow)) { ++final_rejected; continue; }
            FrenetWorldToVehicle(c.map, c.veh);
            const auto profile = EvaluateTerrain(c.veh, 0, false, slow, continuing);
            if (profile.speed <= 0.0) { ++final_rejected; continue; }
            c.l1 = cand.l1; c.l2 = cand.l2;
            const auto weighted = [&](double l1, double l2) {
                return cand.two_layer ? 0.35 * std::abs(l1) + 0.65 * std::abs(l2) : std::abs(l1);
            };
            c.cost = profile.cost * horizon / std::max(0.1, std::min(terrain_prediction_length_, double(c.map.back().s))) +
                terrain_offset_weight_ * weighted(c.l1, c.l2) + frenet_cfg_.dkappa_weight * cand.dkappa_integral;
            // terrain_switch_weight 仅用于旧生成器。Frenet 通过轨迹几何一致性和切换迟滞抑制抖动。
            if (terrain_consistency_weight_ > 0) c.cost += terrain_consistency_weight_ *
                ComputePathDeviationL2(c.map, previous_terrain_path_);
            if (!std::isfinite(c.cost)) continue;
            for (std::size_t i = 0; i < c.map.size(); i += 4) {
                geometry_msgs::msg::Pose p;
                p.position.x = c.map[i].x; p.position.y = c.map[i].y;
                tf2::Quaternion q;
                q.setRPY(0, 0, c.map[i].phi);
                p.orientation = tf2::toMsg(q);
                LocalPathCluster_msg.poses.push_back(p);
            }
            if (have_terrain_offset_ && std::abs(c.l1 - prev_frenet_l1_) < 0.05 &&
                std::abs(c.l2 - prev_frenet_l2_) < 0.05 && c.cost < prior.cost) prior = c;
            if (c.cost < best.cost) best = std::move(c);
        }
    };
    if (stitch) select(stitch_pose, stitched_k, true, frenet_cfg_, false);
    if (best.map.empty()) select(state_now, raw_k, false, frenet_cfg_, false);
    if (best.map.empty() && enable_slow_curve_retry_ && SlowCurveMotionAllowed(slow_curve_speed_, continuing)) {
        const double start_k = SlowCurveStartK(continuing);
        auto recovery = frenet_cfg_;
        recovery.max_curvature = slow_curve_max_k_;
        recovery.max_dkappa_ds = slow_curve_max_dk_;
        recovery.sample_ds_m = std::min(0.05, recovery.sample_ds_m);
        select(state_now, start_k, false, recovery, true);
        // A longer lateral transition can still hit a nearby obstacle.
        // Try an earlier lateral target without shortening the final horizon.
        if (best.map.empty() && recovery.layer1_length_m > 2.5 &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() < 1.0/RATE) {
            recovery.layer1_length_m = 2.5;
            select(state_now, start_k, false, recovery, true);
        }
        if (continuing && best.map.empty() && TryContinueSlowCurve(start_k)) return true;
        slow_curve_active_ = !best.map.empty();
        RCLCPP_DEBUG(node_->get_logger(), "Slow curve retry selected=%d", int(slow_curve_active_));
    }
    if (best.map.empty()) {
        previous_terrain_path_.clear();
        have_terrain_offset_ = false;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
            "Frenet rejected: geometry=%zu map=%zu final=%zu stitched=%d",
            geometry_rejected, map_rejected, final_rejected, stitch);
        return false;
    }
    if (!prior.map.empty() && best.cost >= prior.cost * (1.0 - terrain_switch_hysteresis_)) best = std::move(prior);
    path_pdt = std::move(best.map);
    path_pdt_veh = std::move(best.veh);
    previous_terrain_path_ = path_pdt;
    prev_frenet_l1_ = best.l1;
    prev_frenet_l2_ = best.l2;
    have_terrain_offset_ = true;
    // Debug topic retains its legacy meaning: the terminal lateral offset.
    selected_frenet_ref_ = path_local;
    for (auto & p : selected_frenet_ref_) {
        p.x -= best.l2 * std::sin(p.phi);
        p.y += best.l2 * std::cos(p.phi);
    }
    return true;
}
