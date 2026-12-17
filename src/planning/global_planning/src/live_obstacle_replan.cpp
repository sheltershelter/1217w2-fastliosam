#include "global_planning/global_planning.h"
#include "global_planning/replan_hold_policy.hpp"
#include "common/terrain_cost.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
constexpr double observation_timeout = 0.55;
constexpr double obstacle_hold = 5.0;
constexpr double pending_obstacle_hold = 12.0;
constexpr double replan_interval = 0.50;
constexpr double replan_cooldown = 1.50;

geometry_msgs::msg::Point interpolate(const geometry_msgs::msg::Point & a,
                                      const geometry_msgs::msg::Point & b, double fraction)
{
    geometry_msgs::msg::Point p;
    p.x = a.x + fraction * (b.x - a.x);
    p.y = a.y + fraction * (b.y - a.y);
    return p;
}

double segmentFraction(double x, double y, const geometry_msgs::msg::Point & a,
                       const geometry_msgs::msg::Point & b)
{
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length_squared = dx * dx + dy * dy;
    if (length_squared < 1e-12) return 0.0;
    return std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length_squared, 0.0, 1.0);
}

struct PathProjection
{
    std::size_t end_index = 1;
    geometry_msgs::msg::Point point;
    double distance = std::numeric_limits<double>::infinity();
};

PathProjection projectOntoPath(const nav_msgs::msg::Path & route, double x, double y)
{
    PathProjection closest;
    for (std::size_t i = 1; i < route.poses.size(); ++i) {
        const auto & a = route.poses[i - 1].pose.position;
        const auto & b = route.poses[i].pose.position;
        const auto p = interpolate(a, b, segmentFraction(x, y, a, b));
        const auto distance = std::hypot(p.x - x, p.y - y);
        if (distance < closest.distance) closest = {i, p, distance};
    }
    return closest;
}

bool freshStamp(const builtin_interfaces::msg::Time & stamp, const rclcpp::Time & now, double timeout)
{
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000 || (!stamp.sec && !stamp.nanosec)) return false;
    const auto age = (now - rclcpp::Time(stamp)).seconds();
    return age >= -0.1 && age <= timeout;
}
}

void GlobalPlanning::receive_base_map(const nav_msgs::msg::OccupancyGrid & map,
                                      const std::vector<int8_t> * clearance_costs)
{
    if (map_flag && (clearance_costs || !active_path_.poses.empty())) invalidate_path();
    if (!enable_global_obstacle_replan_) {
        set_map(map, clearance_costs);
        return;
    }
    static_map_ = map;
    static_has_clearance_ = clearance_costs != nullptr;
    static_clearance_ = clearance_costs ? *clearance_costs : std::vector<int8_t>{};
    pending_observations_.clear();
    obstacle_votes_.clear();
    live_obstacles_.clear();
    ground_frames_.clear();
    checked_local_map_.reset();
    last_local_received_ = last_observation_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    obstacle_replan_pending_ = false;
    apply_live_obstacle_map({});
}

void GlobalPlanning::receive_local_map(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map)
{
    const auto & q = map->info.origin.orientation;
    const auto & o = map->info.origin.position;
    const auto & stamp = map->header.stamp;
    if (!map_flag) return;
    if (map->header.frame_id != "veh" || stamp.sec < 0 || stamp.nanosec >= 1000000000 ||
        (!stamp.sec && !stamp.nanosec) || !map->info.width || !map->info.height ||
        static_cast<std::uint64_t>(map->info.width) * map->info.height != map->data.size() ||
        map->data.size() > 10000000 || !std::isfinite(map->info.resolution) ||
        map->info.resolution < 0.03 || map->info.resolution > 1.0 ||
        !std::isfinite(o.x + o.y + q.x + q.y + q.z + q.w) ||
        std::abs(q.x) + std::abs(q.y) + std::abs(q.z) > 1e-5 ||
        std::abs(std::abs(q.w) - 1.0) > 1e-5) {
        checked_local_map_.reset();
        pending_observations_.clear();
        last_observation_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        for (auto & entry : live_obstacles_) entry.second.clear_frames = 0;
        return;
    }
    const auto time = rclcpp::Time(stamp);
    const double age = (node_->now() - time).seconds();
    if (age < -0.1 || age > observation_timeout || time <= last_local_received_) return;
    last_local_received_ = time;
    pending_observations_.push_back(std::move(map));
    if (pending_observations_.size() > 5) pending_observations_.pop_front();
}

void GlobalPlanning::add_obstacle_observation(const nav_msgs::msg::OccupancyGrid & map,
                                              const geometry_msgs::msg::TransformStamped & pose)
{
    const auto stamp = rclcpp::Time(map.header.stamp);
    if ((stamp - last_observation_).seconds() > 0.40) obstacle_votes_.clear();
    while (!obstacle_votes_.empty() && (stamp - obstacle_votes_.front().first).seconds() > 0.75)
        obstacle_votes_.pop_front();
    last_observation_ = stamp;

    // Only the forward region covered by the front detector acts as an
    // observation source. Project using the pose at the scan timestamp.
    const int cols = static_map_.info.width, rows = static_map_.info.height;
    const double yaw = tf2::getYaw(pose.transform.rotation);
    const double tx = pose.transform.translation.x, ty = pose.transform.translation.y;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double res = map.info.resolution;
    const auto hard_min = enable_continuous_terrain_ ? terrain_cost::hard_min : terrain_cost::lethal;
    const auto & local_origin = map.info.origin.position;
    std::set<std::size_t> hits, nearby_hits;
    for (std::size_t k = 0; k < map.data.size(); ++k) {
        if (map.data[k] < hard_min) continue;
        const double x = local_origin.x + (k % map.info.width + 0.5) * res;
        const double y = local_origin.y + (k / map.info.width + 0.5) * res;
        if (x < 0.35 - res / 2 || x > 4.5 + res / 2 || std::abs(y) > 1.20 + res / 2) continue;
        const double fx = (tx + c * x - s * y - ori_x_) / res_;
        const double fy = (ty + s * x + c * y - ori_y_) / res_;
        if (!(fx >= 0.0 && fx < cols && fy >= 0.0 && fy < rows)) continue;
        const auto ix = static_cast<int>(fx), iy = static_cast<int>(fy);
        const auto index = static_cast<std::size_t>(iy) * cols + ix;
        hits.insert(index);
        nearby_hits.insert(index);
        // Allow a one-cell registration shift across frames.
        if (ix > 0) nearby_hits.insert(index - 1);
        if (ix + 1 < cols) nearby_hits.insert(index + 1);
        if (iy > 0) nearby_hits.insert(index - cols);
        if (iy + 1 < rows) nearby_hits.insert(index + cols);
    }
    if (obstacle_votes_.size() == 5) obstacle_votes_.pop_front();
    obstacle_votes_.emplace_back(stamp, nearby_hits);
    for (const auto index : hits) {
        if (static_map_.data[index] >= hard_min) continue;
        const auto votes = std::count_if(obstacle_votes_.begin(), obstacle_votes_.end(),
            [&](const auto & row) { return row.second.count(index) != 0; });
        if (votes >= 3) {
            auto & obstacle = live_obstacles_[index];
            obstacle.last_occupied = stamp;
            obstacle.clear_frames = 0;
        }
    }

    // The legacy traversability layer can be zero in unobserved cells.
    // Match the raw ground support of this scan before calling a cell clear.
    const auto evidence = std::find_if(ground_frames_.rbegin(), ground_frames_.rend(),
        [&](const auto & grid) { return grid.getTimestamp() == static_cast<std::uint64_t>(stamp.nanoseconds()); });
    for (auto & [index, obstacle] : live_obstacles_) {
        const double dx = ori_x_ + (index % cols + 0.5) * res_ - tx;
        const double dy = ori_y_ + (index / cols + 0.5) * res_ - ty;
        const double x = c * dx + s * dy;
        const double y = -s * dx + c * dy;
        const double col = (x - local_origin.x) / res;
        const double row = (y - local_origin.y) / res;
        if (nearby_hits.count(index) || evidence == ground_frames_.rend() ||
            x < 0.35 || x > 4.5 || std::abs(y) > 1.20 ||
            col < 0 || row < 0 || col >= map.info.width || row >= map.info.height) {
            obstacle.clear_frames = 0;
            continue;
        }
        const auto cost = map.data[static_cast<std::size_t>(row) * map.info.width +
                                   static_cast<std::size_t>(col)];
        const grid_map::Position point(x, y);
        if (cost < 0 || cost > 50 || !evidence->isInside(point) ||
            !std::isfinite(evidence->atPosition("elevation_low", point))) {
            obstacle.clear_frames = 0;
            continue;
        }
        if ((stamp - obstacle.last_clear).seconds() > 0.25) obstacle.clear_frames = 0;
        obstacle.clear_frames = std::min(3u, obstacle.clear_frames + 1);
        obstacle.last_clear = stamp;
    }
}

bool GlobalPlanning::route_intersects_obstacles(const nav_msgs::msg::Path & route,
    const std::set<std::size_t> & cells, double x, double y, double lookahead) const
{
    if (route.poses.size() < 2 || cells.empty()) return false;
    const auto projection = projectOntoPath(route, x, y);
    const double margin = obstacle_replan_clearance_ + res_ * std::sqrt(0.5);
    auto a = projection.point;
    for (std::size_t i = projection.end_index; i < route.poses.size() && lookahead > 0.0; ++i) {
        const auto & endpoint = route.poses[i].pose.position;
        const auto length = std::hypot(endpoint.x - a.x, endpoint.y - a.y);
        const auto b = length > lookahead ? interpolate(a, endpoint, lookahead / length) : endpoint;
        for (const auto cell : cells) {
            const double cx = ori_x_ + (cell % static_map_.info.width + 0.5) * res_;
            const double cy = ori_y_ + (cell / static_map_.info.width + 0.5) * res_;
            const auto p = interpolate(a, b, segmentFraction(cx, cy, a, b));
            if (std::hypot(cx - p.x, cy - p.y) <= margin) return true;
        }
        lookahead -= length;
        a = endpoint;
    }
    return false;
}

bool GlobalPlanning::can_hold_route(const geometry_msgs::msg::TransformStamped & pose,
                                    const std::set<std::size_t> & cells) const
{
    const auto now = node_->now();
    const auto reject = [&](const char * reason) {
        RCLCPP_DEBUG(node_->get_logger(), "Cannot hold the old route: %s", reason);
        return false;
    };
    const auto & route = checked_local_path_;
    const double route_age = (now - local_path_received_).seconds();
    const double speed = wheel_speed_.twist.linear.x;
    if (active_path_.poses.empty() || route.poses.size() < 2 || route.header.frame_id != "map" ||
        route.header.stamp != task_stamp_ || route_age < 0.0 || route_age > 0.25 ||
        wheel_speed_.header.frame_id != "base_link" || !std::isfinite(speed) || speed < -0.05 ||
        speed > 2.0 || !freshStamp(wheel_speed_.header.stamp, now, 0.25) ||
        !checked_local_map_ || !freshStamp(checked_local_map_->header.stamp, now, 0.35))
        return reject("local trajectory, wheel speed or costmap is unavailable or stale");

    const auto & vehicle = pose.transform.translation;
    const auto projection = projectOntoPath(route, vehicle.x, vehicle.y);
    if (projection.distance > 0.30) return reject("the vehicle is outside the local trajectory corridor");
    const double scan_age = std::max(0.0, (now - rclcpp::Time(checked_local_map_->header.stamp)).seconds());
    const double moving_speed = std::max(0.0, speed);
    // Account for one retry interval plus the scan age and a full stop on
    // the existing local trajectory. The corridor includes the vehicle nose.
    const double travel = moving_speed * (replan_interval + 0.30 + scan_age) +
        moving_speed * moving_speed / 4.0 + 0.65;
    if (route_intersects_obstacles(route, cells, vehicle.x, vehicle.y, travel))
        return reject("the stopping corridor intersects confirmed global occupation");

    const auto & grid = *checked_local_map_;
    const auto & origin = grid.info.origin.position;
    const auto & scan_pose = checked_local_pose_.transform.translation;
    const auto yaw = tf2::getYaw(checked_local_pose_.transform.rotation);
    const double c = std::cos(yaw), s = std::sin(yaw), res = grid.info.resolution;
    constexpr double radius = 0.38;
    auto clear_at = [&](double x, double y) {
        const double dx = x - scan_pose.x, dy = y - scan_pose.y;
        const double px = c * dx + s * dy - origin.x;
        const double py = -s * dx + c * dy - origin.y;
        const auto left = static_cast<int>(std::floor((px - radius) / res));
        const auto right = static_cast<int>(std::floor((px + radius) / res));
        const auto bottom = static_cast<int>(std::floor((py - radius) / res));
        const auto top = static_cast<int>(std::floor((py + radius) / res));
        if (left < 0 || bottom < 0 || right >= static_cast<int>(grid.info.width) ||
            top >= static_cast<int>(grid.info.height)) return false;
        for (int row = bottom; row <= top; ++row) {
            for (int col = left; col <= right; ++col) {
                const auto cost = grid.data[row * grid.info.width + col];
                if (global_replan::localCellClearForHold(cost, enable_continuous_terrain_, terrain_cost::hard_min)) continue;
                const double gx = std::clamp(px, col * res, (col + 1) * res);
                const double gy = std::clamp(py, row * res, (row + 1) * res);
                if (std::hypot(px - gx, py - gy) <= radius) return false;
            }
        }
        return true;
    };
    if (!clear_at(vehicle.x, vehicle.y)) return reject("the current footprint has no clear local grid coverage");
    double remaining = travel;
    auto a = projection.point;
    for (auto i = projection.end_index; i < route.poses.size(); ++i) {
        const auto & b = route.poses[i].pose.position;
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        if (!std::isfinite(length)) return reject("the local trajectory has invalid geometry");
        if (length < 1e-6) continue;
        const double covered = std::min(remaining, length);
        const int samples = std::max(1, static_cast<int>(std::ceil(covered / 0.10)));
        for (int step = 0; step <= samples; ++step) {
            const auto p = interpolate(a, b, covered * step / (samples * length));
            if (!clear_at(p.x, p.y)) return reject("the stopping corridor has no clear local grid coverage");
        }
        remaining -= covered;
        if (remaining <= 1e-6) return true;
        a = b;
    }
    return reject("the local trajectory ends inside the stopping corridor");
}

void GlobalPlanning::publish_replan_speed_limit(bool hold)
{
    if (!pub_replan_speed_limit_) return;
    geometry_msgs::msg::TwistStamped limit;
    limit.header.frame_id = "map";
    limit.header.stamp = task_stamp_;
    limit.twist.linear.x = hold ? 0.65 : std::numeric_limits<double>::max();
    pub_replan_speed_limit_->publish(limit);
}

void GlobalPlanning::apply_live_obstacle_map(const std::set<std::size_t> & cells)
{
    auto map = static_map_;
    auto clearance = static_clearance_;
    for (const auto i : cells) {
        map.data[i] = 100;
        if (i < clearance.size()) clearance[i] = -1;
    }
    set_map(map, static_has_clearance_ ? &clearance : nullptr);
    applied_obstacle_cells_ = cells;
    last_overlay_update_ = node_->now();
}

void GlobalPlanning::update_live_obstacles()
{
    if (!map_flag) return;
    const auto now = node_->now();
    while (!pending_observations_.empty()) {
        const auto & scan = pending_observations_.front();
        const auto time = rclcpp::Time(scan->header.stamp);
        if ((now - time).seconds() <= observation_timeout) {
            try {
                const auto transform = buffer_.lookupTransform("map", "veh", time);
                add_obstacle_observation(*scan, transform);
                checked_local_map_ = scan;
                checked_local_pose_ = transform;
            } catch (const tf2::TransformException & error) {
                // NDT can finish after the costmap for the same scan.
                RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                    "Waiting for TF at live obstacle observation: %s", error.what());
                break;
            }
        }
        pending_observations_.pop_front();
    }
    const double observation_age = (now - last_observation_).seconds();
    const bool fresh = observation_age >= -0.1 && observation_age <= observation_timeout;
    std::set<std::size_t> cells, added;
    for (auto entry = live_obstacles_.begin(); entry != live_obstacles_.end();) {
        const auto & obstacle = entry->second;
        const double hold = obstacle_replan_pending_ ? pending_obstacle_hold : obstacle_hold;
        if (fresh && obstacle.clear_frames == 3 && obstacle.last_clear == last_observation_ &&
            (now - obstacle.last_occupied).seconds() >= hold) {
            entry = live_obstacles_.erase(entry);
            continue;
        }
        cells.insert(entry->first);
        if (!applied_obstacle_cells_.count(entry->first)) added.insert(entry->first);
        ++entry;
    }

    if (!fresh) {
        if (holding_previous_route_) invalidate_path();
        return;
    }
    const bool map_changed = cells != applied_obstacle_cells_;
    if (!obstacle_replan_pending_ && !map_changed) return;
    if (goal_request_) {
        try {
            const auto pose = buffer_.lookupTransform("map", "veh", rclcpp::Time(0));
            const auto & p = pose.transform.translation;
            if (!freshStamp(pose.header.stamp, now, tf_timeout_sec_)) {
                if (holding_previous_route_) invalidate_path();
                return;
            }
            if (!obstacle_replan_pending_ && !active_path_.poses.empty()) {
                const auto & end = active_path_.poses.back().pose.position;
                obstacle_replan_pending_ = std::hypot(p.x - end.x, p.y - end.y) >
                    obstacle_replan_goal_stop_distance_ &&
                    route_intersects_obstacles(active_path_, added, p.x, p.y);
            }
            if (obstacle_replan_pending_) {
                const bool has_route = !active_path_.poses.empty();
                const bool safe_to_hold = has_route && can_hold_route(pose, cells);
                const bool cooling_down = last_replan_success_.nanoseconds() != 0 &&
                    (now - last_replan_success_).seconds() < replan_cooldown;
                const auto & last = last_replan_pose_.transform;
                const bool pose_changed = last_obstacle_replan_.nanoseconds() == 0 ||
                    std::hypot(p.x - last.translation.x, p.y - last.translation.y) > 0.20 ||
                    std::abs(std::remainder(tf2::getYaw(pose.transform.rotation) - tf2::getYaw(last.rotation),
                                            2.0 * std::acos(-1.0))) > 0.15;
                const double since_last = last_obstacle_replan_.nanoseconds() == 0 ?
                    replan_interval : (now - last_obstacle_replan_).seconds();
                using global_replan::ReplanAction;
                const auto action = global_replan::decideReplanAction({enable_continuous_terrain_,
                    has_route, safe_to_hold, cooling_down, since_last, replan_interval, 0.10,
                    map_changed, pose_changed});
                if (action == ReplanAction::WaitStopped) {
                    if (has_route && !safe_to_hold) invalidate_path();
                    return;
                }
                if ((action == ReplanAction::HoldPrevious ||
                     (enable_continuous_terrain_ && safe_to_hold && action == ReplanAction::ReplanNow)) &&
                    !holding_previous_route_) {
                    holding_previous_route_ = true;
                    publish_replan_speed_limit(true);
                }
                if (action == ReplanAction::HoldPrevious) return;
                if (action == ReplanAction::InvalidateAndReplanNow) {
                    // Do not leave an unchecked route authorized during the synchronous solve.
                    invalidate_path();
                    RCLCPP_INFO(node_->get_logger(), "Old corridor unsafe or unverified; stopped route before immediate replan");
                }

                if (map_changed) apply_live_obstacle_map(cells);
                last_obstacle_replan_ = now;
                last_replan_pose_ = pose;
                if (plan_to_goal(*goal_request_)) {
                    obstacle_replan_pending_ = false;
                    last_replan_success_ = node_->now();
                    holding_previous_route_ = false;
                    publish_replan_speed_limit(false);
                    RCLCPP_INFO(node_->get_logger(), "Replanned the current goal around confirmed local obstacles");
                } else if (!active_path_.poses.empty()) {
                    if (can_hold_route(pose, cells)) {
                        if (!holding_previous_route_) {
                            holding_previous_route_ = true;
                            publish_replan_speed_limit(true);
                            RCLCPP_WARN(node_->get_logger(), "Replan failed; keeping the checked local corridor at reduced speed");
                        }
                    } else {
                        invalidate_path();
                    }
                }
                return;
            }
        } catch (const tf2::TransformException &) {
            if (holding_previous_route_) invalidate_path();
            return;
        }
    }
    if (!obstacle_replan_pending_ && map_changed &&
        (now - last_overlay_update_).seconds() >= 0.40) apply_live_obstacle_map(cells);
}
