#include "lattice_planner/lattice_planner.h"
#include "lattice_planner/alignment_probe.hpp"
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

bool Lattice::StartAlignmentSweepClear(bool * missing_coverage) const
{
    if (terrain_grid_.empty() || map_res <= 0) return false;
    try {
        // Reproject the fixed pivot to the actual grid timestamp, never use a
        // latest TF for a grid taken while the vehicle was rotating.
        const auto tf = buffer_.lookupTransform("map", "veh", rclcpp::Time(map_stamp_));
        const auto & p = tf.transform.translation;
        const double yaw = tf2::getYaw(tf.transform.rotation);
        const auto & center = alignment_target_.pose.position;
        const double dx = center.x - p.x, dy = center.y - p.y;
        const double x = std::cos(yaw) * dx + std::sin(yaw) * dy;
        const double y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        const double vx = state_now.x - p.x, vy = state_now.y - p.y;
        const double now_x = std::cos(yaw) * vx + std::sin(yaw) * vy;
        const double now_y = -std::sin(yaw) * vx + std::cos(yaw) * vy;
        // Preserve the legacy map extent check independently of the W2 cost radius.
        const double r = OBS_DIS + std::max(collision_circle_spacing, rear_collision_circle_spacing) +
            front_obstacle_tracking_margin_m_ + 0.10;
        scout_hardware::SweepDiagnostics report;
        scout_hardware::AlignmentProbe probe;
        const bool clear = scout_hardware::alignmentClear(terrain_grid_, map_rows, map_cols,
            map_o_x, map_o_y, map_res, x, y, AngleDifference(state_now.yaw, yaw),
            AngleDifference(tf2::getYaw(alignment_target_.pose.orientation), state_now.yaw),
            r, alignment_four_disks_, report, probe, alignment_high_cost_radius_m_,
            alignment_max_drift_m_, now_x, now_y, alignment_allow_partial_unknown_, alignment_skip_unknown_ratio_);
        if (missing_coverage)
            *missing_coverage = !clear && report.valid && !report.high_cost && probe.missing_coverage;
        if (clear && probe.touched_unknown) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                "Alignment sweep accepted with partial unknown coverage, pivot_offset=%.3f m",
                std::hypot(x, y));
        }
        if (!clear) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                "Alignment sweep blocked four_disks=%d high_cost_radius=%.3f valid_grid_and_bounds=%d "
                "outer_unknown=%d outer_high_cost=%d pivot_offset=%.3f first_outer_veh=(%.2f,%.2f)",
                int(alignment_four_disks_), alignment_four_disks_ ? alignment_high_cost_radius_m_ : r,
                int(report.valid), report.unknown, report.high_cost,
                std::hypot(x, y), report.first_x, report.first_y);
        }
        return clear;
    } catch (const tf2::TransformException &) {
        return false;
    }
}

bool Lattice::AlignmentStopped()
{
    if (!alignment_recovery_) return std::abs(chassis_yaw_rate_) <= .05;
    const auto & pose = fallback_ndt_;
    const auto stamp = rclcpp::Time(pose.header.stamp).nanoseconds();
    if (!scout_hardware::stationaryWheel(chassis_speed_, chassis_yaw_rate_) ||
        (alignment_paused_ && stamp <= alignment_pause_stamp_)) {
        alignment_stationary_.clear();
        return false;
    }
    if (!alignment_stationary_.empty()) {
        const auto dt = stamp - rclcpp::Time(alignment_stationary_.back().header.stamp).nanoseconds();
        if (dt < 0 || dt > 250000000) alignment_stationary_.clear();
        else if (dt == 0) return false;
    }
    alignment_stationary_.push_back(pose);
    if (alignment_stationary_.size() > 3) alignment_stationary_.pop_front();
    if (alignment_stationary_.size() < 3) return false;
    // Three distinct poses. Pairwise comparison also rejects out-and-back motion.
    for (const auto & a : alignment_stationary_) {
        for (const auto & b : alignment_stationary_) {
            if (!scout_hardware::stationaryDisplacement(a.pose.position.x-b.pose.position.x,
                                                        a.pose.position.y-b.pose.position.y) ||
                std::abs(AngleDifference(tf2::getYaw(a.pose.orientation),tf2::getYaw(b.pose.orientation))) > .02)
                return false;
        }
    }
    return true;
}

bool Lattice::HandleStartAlignment()
{
    if (!enable_start_alignment_ || !UseFrenetTerrainMode()) return false;
    if (alignment_state_ == AlignmentState::Done) return false;
    if (alignment_state_ == AlignmentState::Aborted) {
        PublishNavigationMode(NavigationFallback::BLOCKED);
        return true;
    }
    constexpr double enter = 35.0 * M_PI / 180.0, exit = 15.0 * M_PI / 180.0;
    const auto now = std::chrono::steady_clock::now();
    const bool wheel_fresh = start_turn_wheel_valid_ &&
        InputTimeRemaining(chassis_speed_stamp_, chassis_speed_received_, 0.25) > 0;
    const auto age_ok = [&](const auto & stamp, const auto & received, double limit) {
        const double age = (node_->now() - rclcpp::Time(stamp)).seconds();
        return age >= -.10 && age <= limit && std::chrono::duration<double>(now-received).count() <= limit;
    };
    const bool map_ok = map_flag && age_ok(map_stamp_, map_received_, alignment_map_age_);
    const bool ndt_ok = continuous_ndt_count_ == 3 &&
        age_ok(fallback_ndt_.header.stamp, fallback_ndt_received_, alignment_ndt_age_) &&
        age_ok(tf_stamp_, odom_received_, alignment_ndt_age_);
    const bool feedback = !ins_gap_ && front_obstacle_rearm_after_.nanoseconds() == 0 &&
        wheel_fresh && chassis_speed_ <= (alignment_recovery_ ? scout_hardware::alignment_speed_limit : .03f);
    const bool inputs = feedback && map_ok && ndt_ok && InputsStillFresh();
    if (!inputs) alignment_stationary_.clear();
    if (alignment_state_ == AlignmentState::Idle) {
        if ((have_normal_path_ && normal_goal_stamp_ == source_path_stamp_) || path_ref.size() < 3 ||
            path_local.size() < 2 || near_index_ref_path > 1) return false;
        const auto & a = path_local[0];
        const auto & b = path_local[1];
        const double yaw = std::atan2(b.y-a.y, b.x-a.x);
        if (!std::isfinite(yaw) || std::abs(AngleDifference(yaw, state_now.yaw)) <= enter) return false;
        // Near-goal standstill is not an authorization to rotate.
        if (std::hypot(path_ref.back().x-state_now.x, path_ref.back().y-state_now.y) <= 1.0) return false;
        alignment_target_.header.frame_id = "map";
        alignment_target_.pose.position.x = state_now.x;
        alignment_target_.pose.position.y = state_now.y;
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        alignment_target_.pose.orientation = tf2::toMsg(q);
        if (!inputs || !AlignmentStopped() || !StartAlignmentSweepClear()) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                "Start alignment withheld map_ok=%d ndt_ok=%d feedback=%d stationary_samples=%zu",
                int(map_ok), int(ndt_ok), int(feedback), alignment_stationary_.size());
            InvalidateTrajectory();
            return true;
        }
        InvalidateTrajectory();
        alignment_state_ = AlignmentState::Turning;
        alignment_started_ = now;
        RCLCPP_INFO(node_->get_logger(), "Start alignment authorized with zero linear speed");
    } else {
        const double drift = std::hypot(state_now.x - alignment_target_.pose.position.x,
                                        state_now.y - alignment_target_.pose.position.y);
        const char * reason = nullptr;
        bool missing_coverage = false;
        if (now - alignment_started_ > std::chrono::seconds(32)) reason = "timeout";
        else if (!(drift <= alignment_max_drift_m_)) reason = "pivot drift";
        else if (!feedback) reason = "wheel, INS or obstacle interlock";
        else if (alignment_paused_ && (now-alignment_pause_time_ >= std::chrono::seconds(10) ||
                 now-alignment_last_good_ >= std::chrono::seconds(3)))
            reason = "input recovery timeout";
        else if (!inputs && (!alignment_recovery_ || (map_ok && ndt_ok))) reason = "inputs";
        else if (inputs && !StartAlignmentSweepClear(&missing_coverage) &&
                 !(alignment_recovery_ && missing_coverage)) reason = "map sweep or TF";
        else if (!inputs || missing_coverage) {
            // Remain in Turning/Settling so route invalidation still latches Aborted.
            // No trajectory exists during alignment. Revoke the lease immediately.
            if (!alignment_paused_ && alignment_retries_ >= 2) reason = "retry limit";
            else {
                if (!alignment_paused_) {
                    alignment_paused_ = true;
                    alignment_pause_time_ = alignment_last_good_ = now;
                    alignment_pause_stamp_ = node_->now().nanoseconds();
                    ++alignment_retries_;
                    RCLCPP_WARN(node_->get_logger(),
                        "Alignment paused attempt=%u map_ok=%d ndt_ok=%d missing_coverage=%d",
                        alignment_retries_, int(map_ok), int(ndt_ok), int(missing_coverage));
                }
                alignment_stationary_.clear();
                alignment_clear_frames_ = 0;
                alignment_last_clear_ = rclcpp::Time(map_stamp_).nanoseconds();
                PublishNavigationMode(NavigationFallback::BLOCKED);
                return true;
            }
        } else if (alignment_paused_) {
            const auto stamp = rclcpp::Time(map_stamp_).nanoseconds();
            if (stamp > alignment_pause_stamp_ && stamp > alignment_last_clear_) {
                if (stamp-alignment_last_clear_ > 250000000) alignment_clear_frames_ = 0;
                if (!alignment_clear_frames_) alignment_first_clear_ = stamp;
                alignment_last_good_ = now;
                alignment_last_clear_ = stamp;
                ++alignment_clear_frames_;
            }
            // Require sustained coverage, not a single good scan between TF outages.
            if (!AlignmentStopped() || alignment_clear_frames_ < 3 ||
                alignment_last_clear_ - alignment_first_clear_ < 1500000000 ||
                stamp != alignment_last_clear_) {
                PublishNavigationMode(NavigationFallback::BLOCKED);
                return true;
            }
            alignment_paused_ = false;
            alignment_state_ = AlignmentState::Turning;
            RCLCPP_INFO(node_->get_logger(), "Alignment resumed after stationary confirmation and resweep");
        }
        if (reason) {
            RCLCPP_WARN(node_->get_logger(),
                "Start alignment aborted: %s, drift=%.4f m limit=%.3f m; check clearance and localization before new goal",
                reason, drift, alignment_max_drift_m_);
            InvalidateTrajectory();
            return true;
        }
    }
    const auto error = std::abs(AngleDifference(tf2::getYaw(alignment_target_.pose.orientation), state_now.yaw));
    if (alignment_state_ == AlignmentState::Turning && error <= exit) {
        alignment_state_ = AlignmentState::Settling;
        alignment_settling_ = now;
        alignment_stationary_.clear();
    }
    if (alignment_state_ == AlignmentState::Settling) {
        if (!AlignmentStopped() || now - alignment_settling_ < std::chrono::milliseconds(200)) {
            PublishNavigationMode(NavigationFallback::BLOCKED);
            return true;
        }
        alignment_state_ = AlignmentState::Done;
        RCLCPP_INFO(node_->get_logger(), "Start alignment finished; replanning from the current pose");
        return false;
    }
    alignment_target_.header.stamp = map_stamp_;
    PublishNavigationMode(NavigationFallback::START_ALIGNMENT);
    return true;
}
