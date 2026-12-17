#include "lattice_planner/lattice_planner.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
geometry_msgs::msg::Quaternion YawToQuaternion(const double yaw)
{
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    return tf2::toMsg(q);
}
}

#define ROS_INFO_THROTTLE(period, ...) RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), static_cast<int>((period) * 1000), __VA_ARGS__)
#define ROS_WARN_THROTTLE(period, ...) RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), static_cast<int>((period) * 1000), __VA_ARGS__)
#define ROS_ERROR_THROTTLE(period, ...) RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), static_cast<int>((period) * 1000), __VA_ARGS__)
#define ROS_INFO(...) RCLCPP_INFO(node_->get_logger(), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(node_->get_logger(), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(node_->get_logger(), __VA_ARGS__)

/// @brief 检测前置数据是否全部收到
/// @return 是否收到
bool Lattice::LatticeFlag()
{
    ROS_INFO_THROTTLE(1, "[LocalPlanning]: map_flag = %d, path_flag = %d, odom_flag = %d", map_flag, path_flag, odom_flag);
    const auto steady_now = std::chrono::steady_clock::now();
    auto fresh = [&](const builtin_interfaces::msg::Time & stamp,
                     std::chrono::steady_clock::time_point received, double limit) {
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000) return false;
        const double age = (node_->now() - rclcpp::Time(stamp)).seconds();
        return age >= -0.1 && age <= limit &&
            std::chrono::duration<double>(steady_now - received).count() <= limit;
    };
    const bool wheel_fresh = chassis_speed_valid_ &&
        fresh(chassis_speed_stamp_, chassis_speed_received_, chassis_speed_timeout_sec_);
    const bool valid = map_flag && path_flag && odom_flag &&
        fresh(map_stamp_, map_received_, map_timeout_sec_) &&
        fresh(odom_stamp_, odom_received_, odom_timeout_sec_) &&
        fresh(tf_stamp_, odom_received_, tf_timeout_sec_);
    const bool resume_inputs_fresh = enable_front_obstacle_auto_resume_ && valid && !ins_gap_ &&
        wheel_fresh && chassis_speed_ <= 0.05 && std::abs(chassis_yaw_rate_) <= 0.05 &&
        fresh(map_stamp_, map_received_, fallback_map_timeout_sec_) && continuous_ndt_count_ == 3 &&
        fresh(fallback_ndt_.header.stamp, fallback_ndt_received_, fallback_ndt_timeout_sec_);
    if (!resume_inputs_fresh)
        recovery_clear_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    if (map_flag && path_flag &&
        FrontObstacleStopsNavigation(wheel_fresh ? chassis_speed_ : std::abs(state_now.u),
                                     wheel_fresh ? chassis_yaw_rate_ : state_now.w,
                                     resume_inputs_fresh)) return false;
    if (fallback_pub_ && have_confirmed_odom_) {
        if (!ins_gap_) {
            const bool odom_expired =
                InputTimeRemaining(confirmed_odom_stamp_, confirmed_odom_received_, odom_timeout_sec_) <= 0.0;
            const bool heading_invalid =
                rclcpp::Time(heading_invalid_stamp_) > rclcpp::Time(confirmed_odom_stamp_);
            // Keep using the last confirmed odometry within its normal validity
            // window until the fallback inputs can cover a full planner cycle.
            ins_gap_ = odom_expired || (heading_invalid && FallbackTimeRemaining() >= 1.0 / RATE);
        }
        if (ins_gap_) {
            if (FallbackTimeRemaining() <= 0.0) return false;
            const auto & pose = fallback_ndt_.pose;
            state_now.x = pose.position.x;
            state_now.y = pose.position.y;
            state_now.yaw = tf2::getYaw(pose.orientation);
            state_now.u = chassis_speed_;
            return true;
        }
    }
    if (map_flag && path_flag && odom_flag && !valid && map_stamp_.sec >= 0 && odom_stamp_.sec >= 0 && tf_stamp_.sec >= 0 && map_stamp_.nanosec < 1000000000 && odom_stamp_.nanosec < 1000000000 && tf_stamp_.nanosec < 1000000000)
        ROS_WARN_THROTTLE(1, "[LocalPlanning]: stale input: map=%.3fs odom=%.3fs TF=%.3fs",
            (node_->now() - rclcpp::Time(map_stamp_)).seconds(),
            (node_->now() - rclcpp::Time(odom_stamp_)).seconds(),
            (node_->now() - rclcpp::Time(tf_stamp_)).seconds());
    // A stale grid may only enter the alignment stop/recheck branch.
    // Never allow a normal trajectory to be planned on that grid.
    if (!valid && alignment_recovery_ && map_flag && path_flag && odom_flag &&
        (alignment_state_ == AlignmentState::Turning || alignment_state_ == AlignmentState::Settling) &&
        fresh(odom_stamp_, odom_received_, odom_timeout_sec_) &&
        !fresh(map_stamp_, map_received_, map_timeout_sec_)) {
        return true;
    }
    if (!valid) return false;
    if (use_chassis_speed_normally_) {
        if (!wheel_fresh) {
            ROS_WARN_THROTTLE(1, "[LocalPlanning]: missing, invalid or stale chassis speed");
            return false;
        }
        state_now.u = chassis_speed_;
    }
    return true;
}

bool Lattice::InputsStillFresh() const
{
    if (!map_flag || !path_flag || !odom_flag) return false;
    if (ins_gap_) return FallbackTimeRemaining() > 0.0;
    const auto now = node_->now();
    const auto steady_now = std::chrono::steady_clock::now();
    const auto fresh = [&](const builtin_interfaces::msg::Time & stamp,
                           const std::chrono::steady_clock::time_point received, double limit) {
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000) return false;
        const double age = (now - rclcpp::Time(stamp)).seconds();
        return age >= -0.1 && age <= limit &&
            std::chrono::duration<double>(steady_now - received).count() <= limit;
    };
    return fresh(map_stamp_, map_received_, map_timeout_sec_) &&
        fresh(odom_stamp_, odom_received_, odom_timeout_sec_) &&
        fresh(tf_stamp_, odom_received_, tf_timeout_sec_) &&
        (!use_chassis_speed_normally_ || (chassis_speed_valid_ &&
            fresh(chassis_speed_stamp_, chassis_speed_received_, chassis_speed_timeout_sec_)));
}

bool Lattice::FrontHardCellIntersectsCircle(double px, double py, double margin,
    std::vector<std::pair<double, double>> * occupied_cells) const
{
    const double radius = OBS_DIS + margin;
    if (!front_occupied_index_.intersectsCircle(px, py, radius)) return false;
    if (!occupied_cells) return true;
    bool collision = false;
    for (const auto & cell : front_occupied_cells_) {
        const double dx = std::max({cell.first - px, px - cell.first - map_res, 0.0});
        const double dy = std::max({cell.second - py, py - cell.second - map_res, 0.0});
        if (dx * dx + dy * dy >= radius * radius) continue;
        occupied_cells->push_back(cell);
        collision = true;
    }
    return collision;
}

bool Lattice::FrontObstacleInStoppingSweep(double speed, double yaw_rate,
    std::vector<std::pair<double, double>> * occupied_cells) const
{
    if (front_occupied_cells_.empty()) return false;

    // Brake latency and deceleration are deliberately more conservative than
    // the response measured in the December 2 bag. Include the age of the scan.
    constexpr double reaction_time = 0.30;
    constexpr double brake_deceleration = 2.0;
    constexpr double stop_margin = 0.08;
    const double scan_age = std::max(0.0, (node_->now() - rclcpp::Time(map_stamp_)).seconds());
    speed = std::min(speed, 3.0);
    const double extra_forward_margin = OBS_DIS * std::clamp((speed - 0.45) / 0.35, 0.0, 1.0);
    const double travel = extra_forward_margin + speed * (reaction_time + scan_age) +
        speed * speed / (2.0 * brake_deceleration);
    const int samples = std::max(1, static_cast<int>(std::ceil(std::min(travel, 4.5) / 0.10)));
    const double step = std::min(travel, 4.5) / samples;
    const double curvature = speed >= 0.10 ? yaw_rate / speed : 0.0;
    for (int i = 0; i <= samples; ++i) {
        const double s = i * step;
        if (FrontHardCellIntersectsCircle(collision_circle_spacing + s, 0.0, stop_margin, occupied_cells) &&
            !occupied_cells) return true;
        if (std::abs(curvature) < 1e-3) continue;
        const double angle = curvature * s;
        if (FrontHardCellIntersectsCircle(
                std::sin(angle) / curvature + collision_circle_spacing * std::cos(angle),
                (1.0 - std::cos(angle)) / curvature + collision_circle_spacing * std::sin(angle),
                stop_margin, occupied_cells) && !occupied_cells)
            return true;
    }
    return occupied_cells && !occupied_cells->empty();
}

bool Lattice::FrontObstacleStopsNavigation(double speed, double yaw_rate, bool resume_inputs_fresh)
{
    const auto map_time = rclcpp::Time(map_stamp_);
    std::vector<std::pair<double, double>> occupied_cells;
    if (FrontObstacleInStoppingSweep(speed, yaw_rate,
        enable_front_obstacle_auto_resume_ ? &occupied_cells : nullptr)) {
        front_obstacle_stop_until_ = std::max(front_obstacle_stop_until_,
            map_time + rclcpp::Duration::from_seconds(0.35));
        front_obstacle_rearm_after_ = node_->now();
        recovery_clear_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        if (enable_front_obstacle_auto_resume_) RememberStoppingObstacles(occupied_cells);
        ROS_WARN_THROTTLE(1, "[LocalPlanning]: occupied stopping corridor at %.2f m/s; stopping", speed);
        return true;
    }
    if (front_obstacle_rearm_after_.nanoseconds() == 0) return false;
    if (map_time >= front_obstacle_stop_until_ && speed <= 0.05 &&
        source_path_stamp_.sec >= 0 && source_path_stamp_.nanosec < 1000000000 &&
        rclcpp::Time(source_path_stamp_) > front_obstacle_rearm_after_) {
        ResetObstacleStop();
        return false;
    }
    if (!resume_inputs_fresh || FrontObstacleInStoppingSweep(obstacle_passing_speed_, 0.0) ||
        !StoppingObstaclesObservedClear()) {
        recovery_clear_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    } else if (map_time != recovery_last_map_) {
        const double gap = (map_time - recovery_last_map_).seconds();
        if (recovery_clear_since_.nanoseconds() == 0 || gap <= 0.0 || gap > 0.25)
            recovery_clear_since_ = map_time;
        recovery_last_map_ = map_time;
    }
    if (recovery_clear_since_.nanoseconds() != 0 && map_time >= front_obstacle_stop_until_ &&
        (map_time - recovery_clear_since_).seconds() >= front_obstacle_auto_resume_sec_) {
        // Plan while still latched. Publishing the checked start is the commit.
        return false;
    }
    ROS_WARN_THROTTLE(1, "[LocalPlanning]: obstacle stop latched; waiting for a verified clear restart");
    return true;
}

void Lattice::RememberStoppingObstacles(const std::vector<std::pair<double, double>> & cells)
{
    if (!stopping_observations_valid_) return;
    try {
        const auto pose = buffer_.lookupTransform("map", "veh", rclcpp::Time(map_stamp_));
        const double yaw = tf2::getYaw(pose.transform.rotation);
        const auto & p = pose.transform.translation;
        for (const auto & cell : cells) {
            const double cx = cell.first + 0.5 * map_res, cy = cell.second + 0.5 * map_res;
            const grid_map::Position point(p.x + std::cos(yaw) * cx - std::sin(yaw) * cy,
                                           p.y + std::sin(yaw) * cx + std::cos(yaw) * cy);
            const bool recorded = std::any_of(stopping_obstacles_in_map_.begin(), stopping_obstacles_in_map_.end(),
                [&](const auto & previous) { return (previous - point).norm() <= 0.5 * map_res; });
            if (recorded) continue;
            if (stopping_obstacles_in_map_.size() >= 64) {
                stopping_observations_valid_ = false;
                return;
            }
            stopping_obstacles_in_map_.push_back(point);
        }
    } catch (const tf2::TransformException &) {
        // This scan may precede its TF. Wait for support in subsequent scans.
    }
}

bool Lattice::StoppingObstaclesObservedClear() const
{
    if (!stopping_observations_valid_ || stopping_obstacles_in_map_.empty()) return false;
    const auto stamp = rclcpp::Time(map_stamp_);
    const auto ground = std::find_if(obstacle_ground_frames_.rbegin(), obstacle_ground_frames_.rend(),
        [&](const auto & frame) { return frame.getTimestamp() == static_cast<std::uint64_t>(stamp.nanoseconds()); });
    if (ground == obstacle_ground_frames_.rend()) return false;
    try {
        const auto pose = buffer_.lookupTransform("map", "veh", stamp);
        const auto & p = pose.transform.translation;
        const double yaw = tf2::getYaw(pose.transform.rotation);
        for (const auto & point : stopping_obstacles_in_map_) {
            const double dx = point.x() - p.x, dy = point.y() - p.y;
            const grid_map::Position local(std::cos(yaw) * dx + std::sin(yaw) * dy,
                                          -std::sin(yaw) * dx + std::cos(yaw) * dy);
            if (!ground->isInside(local) || !std::isfinite(ground->atPosition("elevation_low", local)) ||
                FootprintBlocked(static_cast<float>(local.x()), static_cast<float>(local.y()), 0.0f))
                return false;
        }
    } catch (const tf2::TransformException &) {
        return false;
    }
    return true;
}

bool Lattice::AuthorizeObstacleResume()
{
    if (front_obstacle_rearm_after_.nanoseconds() == 0) return true;
    if (path_pdt.size() < 2 || path_pdt_msg.poses.size() < 2) return false;
    const auto last = std::lower_bound(path_pdt.begin(), path_pdt.end(), 0.8f,
        [](const PathNode & point, float station) { return point.s < station; });
    const auto end = last == path_pdt.end() ? last : last + 1;
    const std::vector<PathNode> departure(path_pdt.begin(), end);
    if (departure.size() < 2 || !StartTurnSweepClear(departure, 0, true)) return false;
    ResetObstacleStop();
    obstacle_resume_slow_until_ = rclcpp::Time(map_stamp_) + rclcpp::Duration::from_seconds(1.0);
    PublishObstacleSpeedLimit(obstacle_passing_speed_);
    RCLCPP_INFO(node_->get_logger(), "Obstacle clear; resuming the same goal at %.2f m/s", obstacle_passing_speed_);
    return true;
}

void Lattice::ResetObstacleStop()
{
    front_obstacle_rearm_after_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    recovery_clear_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    recovery_last_map_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    stopping_obstacles_in_map_.clear();
    stopping_observations_valid_ = true;
}

/// @brief 将全局路径截断，范围限制在局部地图内部
bool Lattice::GetLocalPath()
{
    // 获得当前车辆在全局路径中的最近点，然后根据这个最近点开始截断全局路径
    near_index_ref_path = FindNearPoint(path_ref, state_now);
    if (near_index_ref_path < 0) return false;
    path_local.clear();
    path_local_veh.clear();

    // When the endpoint is nearest, retain its incoming segment as geometry.
    // A nearest-sample index alone must not invalidate a not-yet-reached task.
    const std::size_t local_begin = (near_index_ref_path == static_cast<int>(path_ref.size()) - 1 ||
        (UseFrenetTerrainMode() && near_index_ref_path > 0)) ?
        static_cast<std::size_t>(near_index_ref_path - 1) : static_cast<std::size_t>(near_index_ref_path);
    PathNode node_tmp;
    for (size_t i = local_begin; i < path_ref.size(); i++)
    {
        // 大地坐标系转换为车辆坐标系
        node_tmp.x = (path_ref[i].x - state_now.x) * std::cos(state_now.yaw) +
                     (path_ref[i].y - state_now.y) * std::sin(state_now.yaw);

        node_tmp.y = -(path_ref[i].x - state_now.x) * std::sin(state_now.yaw) +
                     (path_ref[i].y - state_now.y) * std::cos(state_now.yaw);

        // 采用tf--0521
        // geometry_msgs::PointStamped path_point_in_map;  
        // geometry_msgs::PointStamped path_point_in_veh;
        // path_point_in_map.header.stamp = ros::Time();
        // path_point_in_map.header.frame_id = "map";
        // path_point_in_map.point.x = path_ref[i].x;
        // path_point_in_map.point.y = path_ref[i].y;
        // path_point_in_map.point.z = 0;
        // // ROS_INFO_THROTTLE(0.25, "[3] Aim's  y---x-inMap: %.3f , %.3f", aim_point_in_map.point.y, aim_point_in_map.point.x);

        // try{
        //     node_tmp = buffer_.transform(path_point_in_map,"veh");
        // }
        // catch(const std::exception& e){
        //     ROS_INFO("TF ERROR:%s",e.what());
        // }
        // 采用tf结束--0521

        // 截取地图内的点
        if (node_tmp.x >= map_o_x && node_tmp.x < map_o_x + map_res * map_cols &&
            node_tmp.y >= map_o_y && node_tmp.y < map_o_y + map_res * map_rows)
        {
            path_local.push_back(path_ref[i]);
            path_local_veh.push_back(node_tmp);
        }
        else
            break;
    }

    if (path_local.size() < 2) return false;
    // 计算路径长度 角度 曲率信息
    path_local[0].phi = std::atan2(path_local[1].y - path_local[0].y, path_local[1].x - path_local[0].x);
    path_local[0].s = 0;
    path_local_veh[0].phi = std::atan2(path_local_veh[1].y - path_local_veh[0].y, path_local_veh[1].x - path_local_veh[0].x);
    path_local_veh[0].s = 0;
    for (size_t i = 1; i < path_local.size(); i++)
    {
        path_local[i].s = path_local[i - 1].s + std::sqrt(std::pow((path_local[i].y - path_local[i - 1].y), 2) + std::pow((path_local[i].x - path_local[i - 1].x), 2));
        path_local_veh[i].s = path_local_veh[i - 1].s + std::sqrt(std::pow((path_local_veh[i].y - path_local_veh[i - 1].y), 2) + std::pow((path_local_veh[i].x - path_local_veh[i - 1].x), 2));

        if (i == path_local.size() - 1)
        {
            path_local[i].phi = std::atan2(path_local[i].y - path_local[i - 1].y, path_local[i].x - path_local[i - 1].x);
            path_local_veh[i].phi = std::atan2(path_local_veh[i].y - path_local_veh[i - 1].y, path_local_veh[i].x - path_local_veh[i - 1].x);
        }
        else
        {
            path_local[i].phi = std::atan2(path_local[i + 1].y - path_local[i - 1].y, path_local[i + 1].x - path_local[i - 1].x);
            path_local_veh[i].phi = std::atan2(path_local_veh[i + 1].y - path_local_veh[i - 1].y, path_local_veh[i + 1].x - path_local_veh[i - 1].x);
        }

        float phi_delta = path_local[i].phi - path_local[i - 1].phi;

        if (phi_delta > M_PI)
        {
            phi_delta -= 2 * M_PI;
        }

        if (phi_delta <= -M_PI)
        {
            phi_delta += 2 * M_PI;
        }

        path_local[i].c = phi_delta / (path_local[i].s - path_local[i - 1].s);
    }
    path_local[0].c = path_local[1].c;

    if (path_local.back().s < Path_Length_min)
    {
        path_local.clear();
        path_local_veh.clear();
        return false;
    }
    return true;
}

/// @brief 在给定的路径上，根据车辆当前位置，寻找最近点下标
/// @param path 待匹配的路径
/// @param veh 车辆当前位置
/// @return 路径中的最近点下标
int Lattice::FindNearPoint(std::vector<PathNode> & path, VehState & veh) // 寻找车辆最近的路点
{
    int near_index = -1;
    float dis_min = std::numeric_limits<float>::infinity();

    for (size_t i = 0; i < path.size(); i++)
    {
        float dis_tmp = std::sqrt(std::pow(path[i].x - veh.x, 2) + std::pow(path[i].y - veh.y, 2));
        if (dis_tmp < dis_min)
        {
            dis_min = dis_tmp;
            near_index = i;
        }
    }
    return near_index;
}

/// @brief 将世界坐标系上的路径点转换到车辆坐标系下
/// @param path_w 输入的世界坐标系下的路径点
/// @param path_v 输出的车辆坐标系下的路径点
void Lattice::PathWorld2Veh(std::vector<PathNode> & path_w, std::vector<PathNode> & path_v)
{
    path_v.clear();
    if (path_w.size() < 2) return;
    path_v.resize(path_w.size());

    for (size_t i = 0; i < path_v.size(); i++)
    {
        path_v[i].c = path_w[i].c;  // signed curvature is invariant under a rigid transform
        path_v[i].x = (path_w[i].x - state_now.x) * std::cos(state_now.yaw) +
                      (path_w[i].y - state_now.y) * std::sin(state_now.yaw); //+ (map_o_x + map_rows/2 * map_res);

        path_v[i].y = -(path_w[i].x - state_now.x) * std::sin(state_now.yaw) +
                      (path_w[i].y - state_now.y) * std::cos(state_now.yaw); //+ (map_o_y + map_cols/2 * map_res);
    }

    for (size_t i = 0; i < path_v.size(); i++)
    {
        if (i == 0)
        {
            path_v[i].phi = std::atan2(path_v[i + 1].y - path_v[i].y, path_v[i + 1].x - path_v[i].x);
            path_v[i].s = 0;
        }
        else
        {
            path_v[i].s = path_v[i - 1].s + std::sqrt(std::pow((path_v[i].x - path_v[i - 1].x), 2) + std::pow((path_v[i].y - path_v[i - 1].y), 2));
            if (i == path_v.size() - 1)
                path_v[i].phi = std::atan2(path_v[i].y - path_v[i - 1].y, path_v[i].x - path_v[i - 1].x);
            else
                path_v[i].phi = std::atan2(path_v[i + 1].y - path_v[i - 1].y, path_v[i + 1].x - path_v[i - 1].x);
        }
    }
}

/// @brief 将车辆坐标系上的路径点转换到世界坐标系下
/// @param path_w 输出的世界坐标系下的路径点
/// @param path_v 输入的车辆坐标系下的路径点
void Lattice::PathVeh2World(std::vector<PathNode> & path_w, std::vector<PathNode> & path_v)
{
    if (path_v.size() < 2)
        return;
    path_w.resize(path_v.size());

    for (size_t i = 0; i < path_v.size(); i++)
    {
        path_w[i].x = path_v[i].x * std::cos(-state_now.yaw) + path_v[i].y * std::sin(-state_now.yaw) + state_now.x;
        path_w[i].y = -path_v[i].x * std::sin(-state_now.yaw) + path_v[i].y * std::cos(-state_now.yaw) + state_now.y;
    }

    for (size_t i = 0; i < path_w.size(); i++)
    {
        if (i == 0)
        {
            path_w[i].phi = std::atan2(path_w[i + 1].y - path_w[i].y, path_w[i + 1].x - path_w[i].x);
        }
        else
        {
            if (i == path_w.size() - 1)
                path_w[i].phi = std::atan2(path_w[i].y - path_w[i - 1].y, path_w[i].x - path_w[i - 1].x);
            else
                path_w[i].phi = std::atan2(path_w[i + 1].y - path_w[i - 1].y, path_w[i + 1].x - path_w[i - 1].x);
        }
    }
}

/// @brief 使用三碰撞圆对预测路径进行碰撞检测
/// @param path 给定的预测路径
/// @param near_index 车辆在当前预测路径上的最近点下标
/// @return 是否会发生碰撞
bool Lattice::ObsCheck(std::vector<PathNode> & path, int near_index)
{
    if (path.size() < 2 || near_index < 0 || near_index >= static_cast<int>(path.size()) || !map_flag)
        return true;
    const float check_length = std::min(obs_path_len_min + std::max(0.0f, state_now.u), obs_path_len_max);
    for (std::size_t i = static_cast<std::size_t>(near_index); i < path.size(); ++i)
    {
        if (!std::isfinite(path[i].x + path[i].y + path[i].s + path[i].phi)) return true;
        if (path[i].s - path[near_index].s > check_length) break;
        if (FootprintBlocked(path[i].x, path[i].y, path[i].phi)) return true;
    }
    return false;
}

bool Lattice::FootprintBlocked(float x, float y, float yaw) const
{
    if (!std::isfinite(x + y + yaw)) return true;
    const double tracking_margin = front_obstacle_tracking_margin_m_;
    for (float offset : {-rear_collision_circle_spacing, 0.0f, collision_circle_spacing}) {
        const float cx = x + offset * std::cos(yaw);
        const float cy = y + offset * std::sin(yaw);
        if (cx - OBS_DIS < map_o_x || cy - OBS_DIS < map_o_y ||
            cx + OBS_DIS >= map_o_x + map_cols * map_res ||
            cy + OBS_DIS >= map_o_y + map_rows * map_res) return true;
        const int col = static_cast<int>(std::floor((cx - map_o_x) / map_res));
        const int row = map_rows - 1 - static_cast<int>(std::floor((cy - map_o_y) / map_res));
        if (row < 0 || row >= map_rows || col < 0 || col >= map_cols ||
            image_dis.at<float>(row, col) * map_res < OBS_DIS ||
            FrontHardCellIntersectsCircle(cx, cy, tracking_margin)) return true;
    }
    return false;
}

/// @brief 是否需要重新规划当前局部路径
/// @return 是否重规划
bool Lattice::WhetherReplan()
{
    if (path_local.empty())
        return false;

    if (start_turn_active_) {
        if (KeepStartTurn()) return false;
        start_turn_active_ = false;
        path_pdt.clear();
        path_pdt_veh.clear();
        return true;
    }

    // 若无预测轨迹，重规划
    if (path_pdt.empty())
    {
        ROS_WARN_THROTTLE(1, "[LocalPlanning]: replan: path_pdt is empty");
        return true;
    }
    // 若有新的全局路径，立刻重规划
    else if (replan_by_new_path)
    {
        ROS_WARN("[LocalPlanning]: replan: new global path");
        replan_by_new_path = false;
        return true;
    }
    else if (enable_terrain_trajectory_ && terrain_plan_map_stamp_ != map_stamp_)
    {
        return true;
    }
    // 否则根据当前路径的状态决定是否需要更新
    else
    {
        // Roll a short horizon before it is consumed. Task completion belongs
        // to tracking's distance-to-goal check, not a sparse reference index.
        int near_index = FindNearPoint(path_pdt, state_now);
        if (near_index < 0) return true;
        const float s_threshold = std::min(path_pdt.back().s * 0.25f,
            std::max(0.1f, std::abs(state_now.u) * 2.0f / RATE));
        if (path_pdt[near_index].s >= s_threshold)
        {
            ROS_WARN("[LocalPlanning]: replan: path_pdt should be updated");
            return true;
        }

        // 若预测轨迹有障碍，重规划
        PathWorld2Veh(path_pdt, path_pdt_veh);
        if (ObsCheck(path_pdt_veh, near_index))
        {
            ROS_WARN("[LocalPlanning]: replan: path_pdt is blocked");
            return true;
        }
    }

    ROS_INFO_THROTTLE(1, "[LocalPlanning]: Do not need to replan");
    return false;
}

/// @brief 将截断的全局路径进行偏移撒点，便于得到多条平行的参考路径
void Lattice::LocalPathOffset()
{
    std::vector<bool> trim_flag(2 * OFFSET_NUM + 1, false); // 修剪旗标
    for (int i = 0; i < LocalPathCluster.size(); i++)
    {
        LocalPathCluster[i].clear();
        float offset = (OFFSET_NUM - i) * OFFSET_DIS; // 路径偏移距离

        PathNode node_tmp;
        for (size_t j = 0; j < path_local.size(); j++)
        {
            // 若曲率为0或曲率半径大于偏移距离，则偏移；否则跳过该路点，需要修剪
            if (path_local[j].c == 0 || std::fabs(1 / path_local[j].c) > std::fabs(offset))
            {
                node_tmp = path_local[j];
                node_tmp.x = path_local[j].x - offset * std::sin(path_local[j].phi);
                node_tmp.y = path_local[j].y + offset * std::cos(path_local[j].phi);
                // node_tmp.phi = path_local[j].phi;

                LocalPathCluster[i].push_back(node_tmp);
            }
            else
                trim_flag[i] = true;
        }
    }

    for (size_t i = 0; i < LocalPathCluster.size(); i++)
    {
        if (trim_flag[i])
        {
            if (LocalPathCluster[i].size() > 2)
                Trim(LocalPathCluster[i]);

            if (LocalPathCluster[i].size() > Poly_Rank)
                Polyfit(LocalPathCluster[i]);
        }
        else
        {
            for (size_t j = 0; j < LocalPathCluster[i].size(); j++)
            {
                if (j == 0)
                {
                    LocalPathCluster[i][j].s = 0;
                    if (LocalPathCluster[i].size() > 1)
                    {
                        LocalPathCluster[i][j].phi = std::atan2(LocalPathCluster[i][j + 1].y - LocalPathCluster[i][j].y,
                                                           LocalPathCluster[i][j + 1].x - LocalPathCluster[i][j].x);
                    }
                }
                else
                {
                    LocalPathCluster[i][j].s = LocalPathCluster[i][j - 1].s + std::sqrt(std::pow(LocalPathCluster[i][j].x - LocalPathCluster[i][j - 1].x, 2) +
                                                                                   std::pow(LocalPathCluster[i][j].y - LocalPathCluster[i][j - 1].y, 2));

                    if (LocalPathCluster[i].size() > 1)
                    {
                        if (j == LocalPathCluster[i].size() - 1)
                        {
                            LocalPathCluster[i][j].phi = std::atan2(LocalPathCluster[i][j].y - LocalPathCluster[i][j - 1].y,
                                                               LocalPathCluster[i][j].x - LocalPathCluster[i][j - 1].x);
                        }
                        else
                        {
                            LocalPathCluster[i][j].phi = std::atan2(LocalPathCluster[i][j + 1].y - LocalPathCluster[i][j - 1].y,
                                                               LocalPathCluster[i][j + 1].x - LocalPathCluster[i][j - 1].x);
                        }
                    }
                }
            }
        }
    }

    // msg部分
    LocalPathCluster_msg.poses.clear();
    for (size_t i = 0; i < LocalPathCluster.size(); i++)
    {
        for (size_t j = 0; j < LocalPathCluster[i].size(); j++)
        {
            geometry_msgs::Pose pose_msg;
            pose_msg.position.x = LocalPathCluster[i][j].x;
            pose_msg.position.y = LocalPathCluster[i][j].y;
            pose_msg.orientation = YawToQuaternion(LocalPathCluster[i][j].phi);

            LocalPathCluster_msg.poses.push_back(pose_msg);
        }
    }
}

/// @brief 将给定的路径进行修剪，去除掉部分偏差过大的点
/// @param path 待修剪的路径
void Lattice::Trim(std::vector<PathNode> & path)
{
    if (path.size() < 2) return;
    std::vector<PathNode> path_tmp;
    int k = -1; // 距离最近点下标

    PathNode node_tmp;
    for (size_t i = 0; i < path.size() - 1; i++)
    {
        node_tmp.x = path[i].x;
        node_tmp.y = path[i].y;
        path_tmp.push_back(node_tmp);

        float dis_min = path[i + 1].s - path[i].s;
        for (size_t j = i + 2; j < path.size() - 1; j++)
        {
            float dis_tmp = std::sqrt(std::pow((path[j].x - path[i].x), 2) + std::pow((path[j].y - path[i].y), 2));
            if (dis_tmp <= dis_min)
            {
                k = j;
                dis_min = dis_tmp;
            }
        }

        if (k != -1)
        {
            i = k - 1;
            k = -1;
        }
    }

    // Retain the reference endpoint, including the actual goal on the center
    // candidate. Repeated tail removal used to shorten every terminal horizon.
    path_tmp.push_back(path.back());

    path.resize(path_tmp.size());
    for (size_t i = 0; i < path.size(); i++)
    {
        path[i].x = path_tmp[i].x;
        path[i].y = path_tmp[i].y;

        if (i == 0)
        {
            path[i].s = 0;

            if (path.size() > 1)
                path[i].phi = std::atan2(path[i + 1].y - path[i].y, path[i + 1].x - path[i].x);
        }
        else
        {
            path[i].s = path[i - 1].s + std::sqrt(std::pow((path[i].x - path[i - 1].x), 2) + std::pow((path[i].y - path[i - 1].y), 2));

            if (path.size() > 1)
            {
                if (i == path.size() - 1)
                    path[i].phi = std::atan2(path[i].y - path[i - 1].y, path[i].x - path[i - 1].x);
                else
                    path[i].phi = std::atan2(path[i + 1].y - path[i - 1].y, path[i + 1].x - path[i - 1].x);
            }
        }
    }
}

/// @brief 将给定的路径进行多项式平滑拟合，将x和y都转换成基于距离的参数方程再进行拟合
/// @param path 待平滑的路径
void Lattice::Polyfit(std::vector<PathNode> & path)
{
    if (path.size() < 4) return;
    const PathNode first = path.front();
    const PathNode last = path.back();
    const std::size_t point_count = path.size();
    int s_col = Poly_Rank + 1;
    A.resize(s_col);
    B.resize(s_col);

    int s_row = path.size();
    S.resize(s_row, s_col);
    P.resize(s_row);

    for (size_t i = 0; i < S.rows(); i++)
    {
        for (size_t j = 0; j < S.cols(); j++)
            S(i, j) = std::pow(path[i].s, j);
    }

    for (size_t i = 0; i < P.size(); i++)
    {
        P[i] = path[i].x;
    }
    A = S.colPivHouseholderQr().solve(P);

    for (size_t i = 0; i < P.size(); i++)
    {
        P[i] = path[i].y;
    }
    B = S.colPivHouseholderQr().solve(P);

    // 拟合步长

    float s_start = path.front().s;
    float s_end = path.back().s;
    float poly_step = (s_end - s_start) / (path.size() - 1);
    if (!std::isfinite(poly_step) || poly_step <= 1e-5f) { path.clear(); return; }
    path.clear();
    PathNode node_tmp;
    for (std::size_t index = 0; index < point_count; ++index)
    {
        const float i = s_start + (s_end - s_start) * index / (point_count - 1);
        node_tmp.x = 0;
        node_tmp.y = 0;

        for (size_t j = 0; j < A.size(); j++)
        {
            node_tmp.x += A[j] * std::pow(i, j);
            node_tmp.y += B[j] * std::pow(i, j);
        }

        path.push_back(node_tmp);
    }
    path.front() = first;
    path.back() = last;

    for (size_t i = 0; i < path.size(); i++)
    {
        if (i == 0)
        {
            path[i].s = 0;
            if (path.size() > 1)
                path[i].phi = std::atan2(path[i + 1].y - path[i].y, path[i + 1].x - path[i].x);
        }
        else
        {
            path[i].s = path[i - 1].s + std::sqrt(std::pow((path[i].x - path[i - 1].x), 2) + std::pow((path[i].y - path[i - 1].y), 2));
            if (path.size() > 1)
            {
                if (i == path.size() - 1)
                    path[i].phi = std::atan2(path[i].y - path[i - 1].y, path[i].x - path[i - 1].x);
                else
                    path[i].phi = std::atan2(path[i + 1].y - path[i - 1].y, path[i + 1].x - path[i - 1].x);
            }
        }
    }
}

/// @brief 对截取的全局路径以及偏移的路径进行跟踪预测，若成功，则输出局部路径
void Lattice::GenTrajectory()
{
    terrain_plan_map_stamp_ = map_stamp_;
    if (enable_start_turn_arc_ && SelectStartTurn()) { slow_curve_active_ = false; return; }
    if (enable_terrain_trajectory_) {
        const bool valid = UseFrenetTerrainMode() ? SelectFrenetTrajectory() : SelectTerrainTrajectory();
        if (!valid) ROS_WARN_THROTTLE(1, "[LocalPlanning]: no valid terrain trajectory");
        return;
    }

    // Keep the previous detour while it still clears the obstacle and passes it.
    // Repeatedly selecting a smaller offset here can steer back toward the same obstacle.
    if (!front_occupied_cells_.empty() && path_local_index != OFFSET_NUM)
    {
        Track(LocalPathCluster[path_local_index], Pdt_len_max);
        PathWorld2Veh(path_pdt, path_pdt_veh);
        if (!ObsCheck(path_pdt_veh, 0)) return;
    }

    // [Pdt_len_min, Pdt_len_max] 是模拟纯跟踪时的更新次数
    for (int len_num = Pdt_len_max; len_num >= Pdt_len_min; len_num = len_num - Pdt_len_step)
    {
        // 从中间路径向两侧路径依次进行判断
        for (int i = 0; i <= OFFSET_NUM; i++)
        {
            Track(LocalPathCluster[OFFSET_NUM + i], len_num);
            PathWorld2Veh(path_pdt, path_pdt_veh);
            if (!ObsCheck(path_pdt_veh, 0))
            {
                path_local_index = OFFSET_NUM + i;
                return;
            }

            if (i == 0)
                continue;

            Track(LocalPathCluster[OFFSET_NUM - i], len_num);
            PathWorld2Veh(path_pdt, path_pdt_veh);
            if (!ObsCheck(path_pdt_veh, 0))
            {
                path_local_index = OFFSET_NUM - i;
                return;
            }
        }
    }

    path_pdt.clear();
    path_pdt_veh.clear();
    ROS_WARN("[LocalPlanning]: Replan Failed!");
}

/// @brief 使用二自由度车辆模型对路径进行跟踪预测
/// @param path 待跟踪的与预测路径
/// @param len 限制的跟踪路径的长度
void Lattice::Track(std::vector<PathNode> & path, int len)
{
    PredictPath(path, len, 0.0f);
}

void Lattice::TrackByArcLength(std::vector<PathNode> & path, const VehState * start_override)
{
    const int steps = static_cast<int>(std::ceil(terrain_prediction_length_ / 0.10)) + 2;
    PredictPath(path, steps, terrain_prediction_length_, start_override);
}

void Lattice::PredictPath(std::vector<PathNode> & path, int len, float target_arc, const VehState * start_override)
{
    path_pdt.clear();
    path_pdt_veh.clear();
    if (path.size() < static_cast<std::size_t>(Path_Size_min)) return;
    float pre_dis = PRE_DIS + u_weight * state_now.u;
    VehState state_tmp = start_override ? *start_override : state_now;
    float predicted_arc = 0.0f;

    // Seed each search from a local window, but retain the global minimum on
    // hairpins and crossings: a block can only be skipped by its distance bound.
    struct SearchBlock { double xmin, ymin, xmax, ymax; };
    constexpr int block_size = 16;
    const int point_count = static_cast<int>(path.size());
    std::vector<SearchBlock> blocks;
    if (target_arc > 0.0f && enable_trajectory_stitching_ && point_count > 2 * block_size) {
        for (int i = 0; i < point_count; i += block_size) {
            SearchBlock b{path[i].x, path[i].y, path[i].x, path[i].y};
            for (int j = i + 1; j < std::min(i + block_size, point_count); ++j) {
                b.xmin = std::min(b.xmin, double(path[j].x));
                b.ymin = std::min(b.ymin, double(path[j].y));
                b.xmax = std::max(b.xmax, double(path[j].x));
                b.ymax = std::max(b.ymax, double(path[j].y));
            }
            blocks.push_back(b);
        }
    }
    int last_track_beg = -1;
    int pre_aim = 0; // 预瞄点下标
    for (size_t i = 1; i < len; i++)
    {
        int track_beg;
        if (last_track_beg < 0 || blocks.empty()) {
            track_beg = FindNearPoint(path, state_tmp);
        } else {
            track_beg = last_track_beg;
            float best = std::numeric_limits<float>::infinity();
            auto visit = [&](int first, int end) {
                for (int j = first; j < end; ++j) {
                    const float distance = std::sqrt(std::pow(path[j].x - state_tmp.x, 2) +
                                                     std::pow(path[j].y - state_tmp.y, 2));
                    if (distance < best || (distance == best && j < track_beg)) {
                        best = distance;
                        track_beg = j;
                    }
                }
            };
            const int lo = std::max(0, last_track_beg - 2);
            const int hi = std::min(point_count, last_track_beg + block_size);
            visit(lo, hi);
            for (int first = 0; first < point_count; first += block_size) {
                const int end = std::min(first + block_size, point_count);
                if (first >= lo && end <= hi) continue;
                const auto & b = blocks[first / block_size];
                const double dx = std::max({b.xmin - state_tmp.x, state_tmp.x - b.xmax, 0.0});
                const double dy = std::max({b.ymin - state_tmp.y, state_tmp.y - b.ymax, 0.0});
                const double bound = best * (1.0 + 4.0 * std::numeric_limits<float>::epsilon());
                if (dx * dx + dy * dy <= bound * bound) visit(first, end);
            }
        }
        if (track_beg < 0) return;
        last_track_beg = track_beg;
        float dis_tmp = std::sqrt(std::pow(path[track_beg].x - state_tmp.x, 2) + std::pow(path[track_beg].y - state_tmp.y, 2));
        if (dis_tmp >= pre_dis)
        {
            pre_aim = track_beg;
        }
        else
        {
            for (size_t j = track_beg; j < path.size(); j++)
            {
                if (path[j].s - path[track_beg].s > pre_dis)
                {
                    pre_aim = j;
                    break;
                }

                if (j == path.size() - 1)
                    pre_aim = path.size() - 1;
            }
        }

        dis_tmp = std::sqrt(std::pow(path[pre_aim].x - state_tmp.x, 2) + std::pow(path[pre_aim].y - state_tmp.y, 2));
        float cmd_u = state_tmp.u;
        if (cmd_u < U_MIN)
            cmd_u = U_MIN;
        // Being nearest to the final sample does not mean reaching it. Keep
        // predicting until within one integration step, then retain that end.
        const float step = target_arc > 0.0f ? std::min(0.10f, target_arc - predicted_arc) : 0.0f;
        if (target_arc > 0.0f && step <= 1e-4f) break;
        const float arrival_step = target_arc > 0.0f ? step : std::max(1e-4f, cmd_u / RATE);
        if (pre_aim == static_cast<int>(path.size()) - 1 && dis_tmp <= arrival_step) {
            path_pdt.push_back(path.back());
            break;
        }
        if (dis_tmp < 1e-4f) break;
        float pre_angle = std::atan2(path[pre_aim].y - state_tmp.y, path[pre_aim].x - state_tmp.x) - state_tmp.yaw;

        float cmd_w = 0;
        if (std::fabs(pre_angle) > ANGLE_MIN)
        {
            float pre_r = dis_tmp / 2 / std::sin(pre_angle);
            cmd_w = cmd_u / pre_r;

            if (cmd_w > W_MAX)
                cmd_w = W_MAX;
            if (cmd_w < -W_MAX)
                cmd_w = -W_MAX;
        }

        // 车辆运动学模型
        if (target_arc > 0.0f) {
            state_tmp.x += step * std::cos(state_tmp.yaw);
            state_tmp.y += step * std::sin(state_tmp.yaw);
            state_tmp.yaw += step * cmd_w / cmd_u;
            predicted_arc += step;
        } else {
            state_tmp.x = state_tmp.x + cmd_u * std::cos(state_tmp.yaw) / RATE;
            state_tmp.y = state_tmp.y + cmd_u * std::sin(state_tmp.yaw) / RATE;
            state_tmp.yaw = state_tmp.yaw + cmd_w / RATE;
        }

        while (state_tmp.yaw > M_PI)
            state_tmp.yaw -= 2 * M_PI;
        while (state_tmp.yaw <= -M_PI)
            state_tmp.yaw += 2 * M_PI;

        PathNode node_tmp;
        node_tmp.x = state_tmp.x;
        node_tmp.y = state_tmp.y;
        node_tmp.phi = state_tmp.yaw;
        path_pdt.push_back(node_tmp);
    }

    for (size_t i = 0; i < path_pdt.size(); i++)
    {
        if (i == 0)
            path_pdt[i].s = 0;
        else
            path_pdt[i].s = path_pdt[i - 1].s + std::sqrt(std::pow((path_pdt[i].x - path_pdt[i - 1].x), 2) + std::pow((path_pdt[i].y - path_pdt[i - 1].y), 2));
    }
}

/// @brief 生成当前所有ros话题所需要的msg消息
void Lattice::GenPathMsg()
{
    path_pdt_msg.poses.clear();
    path_pdt_veh_msg.poses.clear();
    path_local_veh_msg.poses.clear();
    offset_ref_path_veh_msg.poses.clear();
    if (path_local.size() < 2 || path_pdt.size() < 2)
    {
        path_pdt_msg.poses.clear();
        path_pdt_veh_msg.poses.clear();
        path_local_veh_msg.poses.clear();
        offset_ref_path_veh_msg.poses.clear();

        ROS_WARN_THROTTLE(1, "[LocalPlanning]: path_local is too short!");
        return;
    }

    path_local_veh_msg.poses.resize(path_local_veh.size());
    for (size_t i = 0; i < path_local_veh_msg.poses.size(); i++)
    {
        path_local_veh_msg.poses[i].pose.position.x = path_local_veh[i].x;
        path_local_veh_msg.poses[i].pose.position.y = path_local_veh[i].y;
        path_local_veh_msg.poses[i].pose.orientation = YawToQuaternion(path_local_veh[i].phi);
    }

    // 降采样
    // A tight start arc is checked at its published resolution.
    const double interval = (start_turn_active_ || slow_curve_active_) ? 0.0 : (UseFrenetTerrainMode() ? 0.08 :
        (enable_terrain_trajectory_ && terrain_publish_speed_profile_ ? 0.15 : 0.3));
    path_pdt_msg.poses.clear();
    geometry_msgs::PoseStamped p;
    p.pose.position.x = path_pdt.front().x;
    p.pose.position.y = path_pdt.front().y;
    p.pose.orientation = YawToQuaternion(path_pdt.front().phi);
    path_pdt_msg.poses.push_back(p);
    for (size_t i = 1; i < path_pdt.size(); i++)
    {
        geometry_msgs::PoseStamped p_temp;
        p_temp.pose.position.x = path_pdt[i].x;
        p_temp.pose.position.y = path_pdt[i].y;
        if (std::hypot(p_temp.pose.position.x - p.pose.position.x, p_temp.pose.position.y - p.pose.position.y) > interval)
        {
            p_temp.pose.orientation = YawToQuaternion(path_pdt[i].phi);
            path_pdt_msg.poses.push_back(p_temp);
            p = p_temp;
        }
    }
    if (std::hypot(path_pdt.back().x - p.pose.position.x,
                   path_pdt.back().y - p.pose.position.y) > 1e-5) {
        p.pose.position.x = path_pdt.back().x;
        p.pose.position.y = path_pdt.back().y;
        p.pose.orientation = YawToQuaternion(path_pdt.back().phi);
        path_pdt_msg.poses.push_back(p);
    }

    if (UseFrenetTerrainMode() && !start_turn_active_)
        FrenetWorldToVehicle(path_pdt, path_pdt_veh);
    else
        PathWorld2Veh(path_pdt, path_pdt_veh);
    path_pdt_veh_msg.poses.clear();
    geometry_msgs::PoseStamped p2;
    p2.pose.position.x = path_pdt_veh.front().x;
    p2.pose.position.y = path_pdt_veh.front().y;
    p2.pose.orientation = YawToQuaternion(path_pdt_veh.front().phi);
    path_pdt_veh_msg.poses.push_back(p2);
    for (size_t i = 1; i < path_pdt_veh.size(); i++)
    {
        geometry_msgs::PoseStamped p_temp;
        p_temp.pose.position.x = path_pdt_veh[i].x;
        p_temp.pose.position.y = path_pdt_veh[i].y;
        if (std::hypot(p_temp.pose.position.x - p2.pose.position.x, p_temp.pose.position.y - p2.pose.position.y) > interval)
        {
            p_temp.pose.orientation = YawToQuaternion(path_pdt_veh[i].phi);
            path_pdt_veh_msg.poses.push_back(p_temp);
            p2 = p_temp;
        }
    }
    if (std::hypot(path_pdt_veh.back().x - p2.pose.position.x,
                   path_pdt_veh.back().y - p2.pose.position.y) > 1e-5) {
        p2.pose.position.x = path_pdt_veh.back().x;
        p2.pose.position.y = path_pdt_veh.back().y;
        p2.pose.orientation = YawToQuaternion(path_pdt_veh.back().phi);
        path_pdt_veh_msg.poses.push_back(p2);
    }

    std::vector<PathNode> path_tmp;
    if (UseFrenetTerrainMode()) {
        PathWorld2Veh(selected_frenet_ref_.empty() || start_turn_active_ ? path_pdt : selected_frenet_ref_, path_tmp);
    } else {
        PathWorld2Veh(LocalPathCluster[path_local_index], path_tmp);
    }
    offset_ref_path_veh_msg.poses.resize(path_tmp.size());
    for (size_t i = 0; i < offset_ref_path_veh_msg.poses.size(); i++)
    {
        offset_ref_path_veh_msg.poses[i].pose.position.x = path_tmp[i].x;
        offset_ref_path_veh_msg.poses[i].pose.position.y = path_tmp[i].y;
        offset_ref_path_veh_msg.poses[i].pose.orientation = YawToQuaternion(path_tmp[i].phi);
    }
}

void Lattice::InvalidateTrajectory()
{
    if (alignment_state_ == AlignmentState::Turning || alignment_state_ == AlignmentState::Settling)
        alignment_state_ = AlignmentState::Aborted;
    start_turn_active_ = false;
    previous_terrain_path_.clear();
    selected_frenet_ref_.clear();
    PublishNavigationMode(NavigationFallback::BLOCKED);
    slow_curve_active_ = false;
    path_pdt.clear(); path_pdt_veh.clear();
    path_pdt_msg.poses.clear(); path_pdt_veh_msg.poses.clear();
    path_local_veh_msg.poses.clear(); offset_ref_path_veh_msg.poses.clear();
    path_pdt_msg.header.stamp = source_path_stamp_;
    PathPdtPub->publish(path_pdt_msg);
    PublishSpeedLimitedPath();
    PdtPathVehPub->publish(path_pdt_veh_msg);
    PathLocalVehPub->publish(path_local_veh_msg);
    OffsetRefPathVehPub->publish(offset_ref_path_veh_msg);
    LocalPathCluster_msg.poses.clear();
    LocalPathClusterPub->publish(LocalPathCluster_msg);
}
