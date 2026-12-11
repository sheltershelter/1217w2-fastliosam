#include "lattice_planner/lattice_planner.h"
#include "global_planning/curve/dubins.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace
{
constexpr float kSampleStep = 0.06f;
constexpr float kMaxLength = 8.0f;
constexpr float kTailLength = 1.2f;
constexpr float kStartMargin = 0.03f;
constexpr float kTrackingMargin = 0.18f;

float AngleDifference(float first, float second)
{
    return std::remainder(first - second, 2.0 * M_PI);
}

PathNode PointAt(const std::vector<PathNode> & path, float station)
{
    const auto b = std::lower_bound(path.begin() + 1, path.end(), station,
        [](const PathNode & point, float s) { return point.s < s; });
    const auto next = b == path.end() ? path.end() - 1 : b;
    const auto prev = next - 1;
    const float fraction = (station - prev->s) / (next->s - prev->s);
    PathNode point;
    point.x = prev->x + fraction * (next->x - prev->x);
    point.y = prev->y + fraction * (next->y - prev->y);
    point.phi = std::atan2(next->y - prev->y, next->x - prev->x);
    point.s = station;
    return point;
}
}  // namespace

bool Lattice::StartTurnSweepClear(
    const std::vector<PathNode> & path, std::size_t first, bool check_tracking_margin) const
{
    if (!map_flag || first >= path.size()) return false;
    const float cos_yaw = std::cos(state_now.yaw);
    const float sin_yaw = std::sin(state_now.yaw);
    if (FootprintBlocked(0.0f, 0.0f, 0.0f)) return false;
    auto blocked = [&](float x, float y, float heading, float station) {
        const float dx = x - state_now.x;
        const float dy = y - state_now.y;
        const float vx = dx * cos_yaw + dy * sin_yaw;
        const float vy = -dx * sin_yaw + dy * cos_yaw;
        const float relative_yaw = heading - state_now.yaw;
        if (FootprintBlocked(vx, vy, relative_yaw)) return true;
        if (!check_tracking_margin) return false;
        // Allow for corner cutting by the tracker, with a smaller margin at standstill.
        const float margin = kStartMargin + (kTrackingMargin - kStartMargin) * std::min(station, 1.0f);
        for (float side : {-1.0f, -0.5f, 0.5f, 1.0f}) {
            const float offset = side * margin;
            if (FootprintBlocked(vx - offset * std::sin(relative_yaw),
                                 vy + offset * std::cos(relative_yaw), relative_yaw))
                return true;
        }
        return false;
    };
    const auto & join = path[first];
    const float join_yaw = AngleDifference(join.phi, state_now.yaw);
    const int join_steps = static_cast<int>(std::ceil(std::max(
        std::hypot(join.x - state_now.x, join.y - state_now.y) / kSampleStep,
        std::abs(join_yaw) / 0.1f)));
    for (int i = 1; i < join_steps; ++i) {
        const float fraction = static_cast<float>(i) / join_steps;
        if (blocked(state_now.x + fraction * (join.x - state_now.x),
                    state_now.y + fraction * (join.y - state_now.y),
                    state_now.yaw + fraction * join_yaw, join.s * fraction))
            return false;
    }
    for (std::size_t i = first; i < path.size(); ++i) {
        const auto & p = path[i];
        if (blocked(p.x, p.y, p.phi, p.s)) return false;
        if (i == first) continue;
        const auto & previous = path[i - 1];
        const float midpoint_yaw = previous.phi + 0.5f * AngleDifference(p.phi, previous.phi);
        if (blocked(0.5f * (p.x + previous.x), 0.5f * (p.y + previous.y),
                    midpoint_yaw, 0.5f * (p.s + previous.s)))
            return false;
    }
    return true;
}

bool Lattice::SelectStartTurn()
{
    if (start_turn_attempted_goal_ == source_path_stamp_) return false;
    start_turn_attempted_goal_ = source_path_stamp_;
    if (ins_gap_ || !start_turn_wheel_valid_ || chassis_speed_ > 0.03f ||
        std::abs(chassis_yaw_rate_) > 0.05 ||
        InputTimeRemaining(chassis_speed_stamp_, chassis_speed_received_, chassis_speed_timeout_sec_) <= 0.0 ||
        InputTimeRemaining(fallback_ndt_.header.stamp, fallback_ndt_received_, fallback_ndt_timeout_sec_) <= 0.0 ||
        InputTimeRemaining(map_stamp_, map_received_, fallback_map_timeout_sec_) <= 0.0 ||
        path_local.back().s < 1.0f + kTailLength)
        return false;

    const auto & pose = fallback_ndt_.pose;
    if (std::hypot(state_now.x - pose.position.x, state_now.y - pose.position.y) > 0.15 ||
        std::abs(AngleDifference(state_now.yaw, tf2::getYaw(pose.orientation))) > 0.12)
        return false;

    const PathNode entry = PointAt(path_local, 0.8f);
    if (std::abs(AngleDifference(entry.phi, state_now.yaw)) < M_PI_2) return false;
    if (FootprintBlocked(0.0f, 0.0f, 0.0f)) {
        RCLCPP_INFO(node_->get_logger(), "Start turn skipped: starting footprint is blocked");
        return false;
    }

    using Segment = Curve::Dubins::DubinsSegmentType;
    const std::array<double, 3> start{state_now.x, state_now.y, state_now.yaw};
    float best_cost = std::numeric_limits<float>::infinity();
    float best_merge = 0.0f;
    std::vector<PathNode> best;
    int checked = 0;
    int nominal_clear = 0;
    const float last_join = std::min(6.0f, path_local.back().s - kTailLength);
    for (float station = 1.0f; station <= last_join; station += 0.25f) {
        const PathNode join = PointAt(path_local, station);
        const std::array<double, 3> end{join.x, join.y, join.phi};
        for (double radius : {0.4, 0.5, 0.65, 0.85, 1.1, 1.4}) {
            Curve::Dubins dubins(radius, kSampleStep);
            for (const auto & curve : dubins.Paths(start, end)) {
                const double length = curve.RealLength();
                if (!std::isfinite(length) || length < 0.2 || length + kTailLength > kMaxLength ||
                    curve.type[1] != Segment::S || curve.l[0] + curve.l[2] > 1.5 * M_PI)
                    continue;

                // Rank using travel length and total turn under the current yaw limit.
                const float cost = length / U_MIN + (curve.l[0] + curve.l[2]) / W_MAX;
                if (cost >= best_cost) continue;
                const auto samples = dubins.SegmentPath(curve, start);
                std::vector<PathNode> candidate;
                candidate.reserve(samples.size() + 24);
                auto append = [&](PathNode point) {
                    if (!candidate.empty()) {
                        const auto & previous = candidate.back();
                        const float step = std::hypot(point.x - previous.x, point.y - previous.y);
                        if (step <= 1e-4f) return;
                        point.s = previous.s + step;
                    } else {
                        point.s = 0.0f;
                    }
                    candidate.push_back(point);
                };
                for (const auto & sample : samples) {
                    PathNode point;
                    point.x = sample[0];
                    point.y = sample[1];
                    point.phi = sample[2];
                    append(point);
                }
                append(join);
                const float merge = candidate.back().s;
                const int tail_steps = static_cast<int>(std::ceil(kTailLength / kSampleStep));
                for (int i = 1; i <= tail_steps; ++i)
                    append(PointAt(path_local, station + kTailLength * i / tail_steps));
                ++checked;
                if (!StartTurnSweepClear(candidate, 0)) continue;
                ++nominal_clear;
                if (!StartTurnSweepClear(candidate, 0, true)) continue;

                best = std::move(candidate);
                best_cost = cost;
                best_merge = merge;
            }
        }
    }
    if (best.empty()) {
        RCLCPP_INFO(node_->get_logger(),
            "Start turn skipped: no clear arc and merge (%d checked, %d clear before lateral margin)",
            checked, nominal_clear);
        return false;
    }

    path_pdt = std::move(best);
    path_local_index = OFFSET_NUM;
    start_turn_active_ = true;
    start_turn_progress_ = 0;
    start_turn_merge_s_ = best_merge;
    start_turn_started_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(node_->get_logger(), "Start turn selected: %.2f m to merge, %.2f m checked",
        best_merge, path_pdt.back().s);
    return true;
}

bool Lattice::KeepStartTurn()
{
    if (ins_gap_ || path_pdt.empty() ||
        !start_turn_wheel_valid_ ||
        InputTimeRemaining(chassis_speed_stamp_, chassis_speed_received_, chassis_speed_timeout_sec_) <= 0.0 ||
        InputTimeRemaining(fallback_ndt_.header.stamp, fallback_ndt_received_, fallback_ndt_timeout_sec_) <= 0.0 ||
        InputTimeRemaining(map_stamp_, map_received_, fallback_map_timeout_sec_) <= 0.0 ||
        std::chrono::steady_clock::now() - start_turn_started_ > std::chrono::seconds(35))
        return false;

    const float previous_s = path_pdt[start_turn_progress_].s;
    std::size_t nearest = start_turn_progress_;
    float distance = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < path_pdt.size(); ++i) {
        const auto & point = path_pdt[i];
        if (point.s < previous_s - 0.18f) continue;
        if (point.s > previous_s + 0.75f) break;
        const float error = std::hypot(point.x - state_now.x, point.y - state_now.y);
        if (error < distance) {
            distance = error;
            nearest = i;
        }
    }
    const auto & point = path_pdt[nearest];
    const float heading_error = std::abs(AngleDifference(point.phi, state_now.yaw));
    if (distance > kTrackingMargin || heading_error > 0.7f || !StartTurnSweepClear(path_pdt, nearest, true)) {
        RCLCPP_INFO(node_->get_logger(), "Start turn released: clearance or tracking changed");
        return false;
    }
    if (point.s >= start_turn_merge_s_ && heading_error <= 0.26f) {
        RCLCPP_INFO(node_->get_logger(), "Start turn merged into global path");
        return false;
    }
    start_turn_progress_ = std::max(start_turn_progress_, nearest);
    return true;
}
