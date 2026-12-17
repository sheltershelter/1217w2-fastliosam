#include "lattice_planner/lattice_planner.h"

#include <algorithm>
#include <cmath>

namespace
{
constexpr double kModeLease = 0.20;
constexpr int kConfirmationFrames = 3;
constexpr double kPositionSlack = 0.15;
constexpr double kYawSlack = 0.12;

bool ValidStamp(const builtin_interfaces::msg::Time & stamp)
{
    return stamp.sec >= 0 && stamp.nanosec < 1000000000 && (stamp.sec || stamp.nanosec);
}

double YawDifference(double a, double b)
{
    return std::abs(std::remainder(a - b, 2.0 * std::acos(-1.0)));
}
}

double Lattice::InputTimeRemaining(const builtin_interfaces::msg::Time & stamp,
    std::chrono::steady_clock::time_point received, double limit) const
{
    if (!ValidStamp(stamp)) return 0.0;
    const double age = (node_->now() - rclcpp::Time(stamp)).seconds();
    if (age < -0.1) return 0.0;
    const auto elapsed = std::chrono::steady_clock::now() - received;
    return std::max(0.0, limit - std::max(age, std::chrono::duration<double>(elapsed).count()));
}

void Lattice::FallbackNdtCallback(const geometry_msgs::msg::PoseStamped & msg)
{
    const auto received = std::chrono::steady_clock::now();
    const auto & p = msg.pose.position;
    const auto & q = msg.pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    // Keep continuous NDT samples for normal odometry recovery as well. The
    // tighter driving limit is enforced separately by FallbackTimeRemaining.
    if (msg.header.frame_id != "map" || !std::isfinite(p.x + p.y + p.z) ||
        !std::isfinite(norm) || std::abs(norm - 1.0) > 0.01 ||
        !InputTimeRemaining(msg.header.stamp, received, std::max(tf_timeout_sec_, fallback_ndt_timeout_sec_))) {
        continuous_ndt_count_ = 0;
        ins_gap_failed_ |= ins_gap_;
        return;
    }

    if (continuous_ndt_count_ > 0) {
        const double dt = (rclcpp::Time(msg.header.stamp) - rclcpp::Time(fallback_ndt_.header.stamp)).seconds();
        if (dt <= 0.0) return;
        const auto & prev = fallback_ndt_.pose;
        const bool wheel_fresh = chassis_speed_valid_ &&
            InputTimeRemaining(chassis_speed_stamp_, chassis_speed_received_, chassis_speed_timeout_sec_) > 0.0;
        const bool continuous = dt <= fallback_ndt_timeout_sec_ && wheel_fresh &&
            std::hypot(p.x - prev.position.x, p.y - prev.position.y) <= chassis_speed_ * dt + kPositionSlack &&
            YawDifference(tf2::getYaw(q), tf2::getYaw(prev.orientation)) <=
                std::abs(chassis_yaw_rate_) * dt + kYawSlack;
        if (!continuous) {
            // A pose jump is not a timing dropout. Never retry on a new reference.
            if (alignment_recovery_ &&
                (alignment_state_ == AlignmentState::Turning || alignment_state_ == AlignmentState::Settling) &&
                (std::hypot(p.x-prev.position.x,p.y-prev.position.y) > chassis_speed_*dt + kPositionSlack ||
                 YawDifference(tf2::getYaw(q),tf2::getYaw(prev.orientation)) >
                     std::abs(chassis_yaw_rate_)*dt + kYawSlack)) {
                RCLCPP_WARN(node_->get_logger(), "Start alignment aborted: NDT pose jump");
                InvalidateTrajectory();
            }
            continuous_ndt_count_ = 0;
            ins_gap_failed_ |= ins_gap_;
            return;
        }
    }
    continuous_ndt_count_ = std::min(kConfirmationFrames, continuous_ndt_count_ + 1);
    fallback_ndt_ = msg;
    fallback_ndt_received_ = received;
}

void Lattice::HeadingInvalidCallback(const builtin_interfaces::msg::Time & stamp)
{
    if (!have_confirmed_odom_ || !ValidStamp(stamp)) return;
    const rclcpp::Time event_time(stamp);
    if (event_time <= rclcpp::Time(confirmed_odom_stamp_) ||
        event_time <= rclcpp::Time(heading_invalid_stamp_) ||
        (node_->now() - event_time).seconds() < -0.1) return;
    if (!ins_gap_) {
        RCLCPP_WARN(node_->get_logger(), "INS heading became invalid; checking short-gap navigation inputs");
    }
    heading_invalid_stamp_ = stamp;
    recovery_odom_stamp_ = builtin_interfaces::msg::Time{};
    odom_recovery_count_ = 0;
}

bool Lattice::AcceptFallbackOdom(const nav_msgs::msg::Odometry & msg)
{
    const auto & stamp = msg.header.stamp;
    if (!InputTimeRemaining(stamp, odom_received_, odom_timeout_sec_) ||
        !InputTimeRemaining(tf_stamp_, odom_received_, tf_timeout_sec_)) return false;
    if (have_confirmed_odom_) {
        if (rclcpp::Time(stamp) <= rclcpp::Time(confirmed_odom_stamp_)) return false;
        ins_gap_ |= !InputTimeRemaining(confirmed_odom_stamp_, confirmed_odom_received_, odom_timeout_sec_);
    }
    if (ins_gap_) {
        if (ValidStamp(recovery_odom_stamp_) && rclcpp::Time(stamp) <= rclcpp::Time(recovery_odom_stamp_))
            return false;
        if (ValidStamp(recovery_odom_stamp_) &&
            (rclcpp::Time(stamp) - rclcpp::Time(recovery_odom_stamp_)).seconds() > odom_timeout_sec_)
            odom_recovery_count_ = 0;
        recovery_odom_stamp_ = stamp;
        const auto & ndt = fallback_ndt_.pose;
        const bool consistent = continuous_ndt_count_ == kConfirmationFrames &&
            InputTimeRemaining(fallback_ndt_.header.stamp, fallback_ndt_received_, tf_timeout_sec_) > 0.0;
        if (consistent) {
            const double dt = std::abs((rclcpp::Time(tf_stamp_) - rclcpp::Time(fallback_ndt_.header.stamp)).seconds());
            const bool aligned = dt <= 0.15 &&
                std::hypot(state_now.x - ndt.position.x, state_now.y - ndt.position.y) <= kPositionSlack + chassis_speed_ * dt &&
                YawDifference(state_now.yaw, tf2::getYaw(ndt.orientation)) <= kYawSlack + std::abs(chassis_yaw_rate_) * dt;
            odom_recovery_count_ = aligned ? odom_recovery_count_ + 1 : 0;
        } else {
            odom_recovery_count_ = 0;
        }
        if (odom_recovery_count_ < kConfirmationFrames) return true;
        ins_gap_ = ins_gap_failed_ = false;
        odom_recovery_count_ = 0;
        recovery_odom_stamp_ = builtin_interfaces::msg::Time{};
    }
    have_confirmed_odom_ = true;
    confirmed_odom_stamp_ = stamp;
    confirmed_odom_received_ = odom_received_;
    return true;
}

double Lattice::FallbackTimeRemaining() const
{
    if (ins_gap_failed_ || !have_normal_path_ || normal_goal_stamp_ != source_path_stamp_ ||
        !path_flag || !map_flag || !odom_flag || !chassis_speed_valid_ ||
        continuous_ndt_count_ != kConfirmationFrames) return 0.0;
    return std::min({
        InputTimeRemaining(confirmed_odom_stamp_, confirmed_odom_received_, kInsGapLimit),
        InputTimeRemaining(fallback_ndt_.header.stamp, fallback_ndt_received_, fallback_ndt_timeout_sec_),
        InputTimeRemaining(chassis_speed_stamp_, chassis_speed_received_, std::min(chassis_speed_timeout_sec_, 0.25)),
        InputTimeRemaining(map_stamp_, map_received_, std::min(map_timeout_sec_, fallback_map_timeout_sec_))});
}

void Lattice::PublishNavigationMode(uint8_t mode)
{
    if (!fallback_pub_) return;
    const auto now = node_->now();
    const double fallback_remaining = (mode == NavigationFallback::BLOCKED ||
        mode == NavigationFallback::START_ALIGNMENT) ? 0.0 :
        std::min(kModeLease, FallbackTimeRemaining());
    if (mode == NavigationFallback::INS_GAP && fallback_remaining <= 0.0)
        mode = NavigationFallback::BLOCKED;
    NavigationFallback msg;
    msg.mode = mode;
    msg.goal_stamp = source_path_stamp_;
    msg.issued_at = now;
    msg.valid_until = now + rclcpp::Duration::from_seconds(kModeLease);
    if (fallback_remaining > 0.0) {
        msg.fallback_valid_until = now + rclcpp::Duration::from_seconds(fallback_remaining);
        msg.ndt_pose = fallback_ndt_;
    }
    if (mode == NavigationFallback::START_ALIGNMENT) msg.ndt_pose = alignment_target_;
    if (mode == NavigationFallback::BLOCKED) ins_gap_failed_ |= ins_gap_;
    fallback_pub_->publish(msg);
}
