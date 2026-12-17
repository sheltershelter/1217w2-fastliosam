#include "common/parameter_policy.hpp"
#include "common/terrain_cost.hpp"
#include "lattice_planner/lattice_planner.h"
#include "lattice_planner/scout_hardware.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

Lattice::Lattice(const rclcpp::Node::SharedPtr & node)
: node_(node), buffer_(node_->get_clock()), listener_(buffer_, node_)
{
    RATE = 10;
    input_timing_ = std::make_unique<navigation_diagnostics::InputTiming>(
        node_, "/local_planning/input_timing");

    // subscribe
    const std::string global_planning_path_topic = parameter_policy::startup<std::string>(node_, 
        "global_planning_path_topic", "/global_planning/path");
    const std::string odom_topic = parameter_policy::startup<std::string>(node_, 
        "odom_topic", "/odom_by_imu_gnss");
    std::string chassis_speed_topic = parameter_policy::startup<std::string>(node_,
        "chassis_speed_topic", "");
    use_chassis_speed_normally_ = !chassis_speed_topic.empty();
    const bool enable_fallback = parameter_policy::startup<bool>(node_, "enable_ins_gap_fallback", false);
    enable_start_alignment_ = parameter_policy::startup<bool>(node_, "enable_start_alignment", false);
    alignment_recovery_ = parameter_policy::startup<bool>(node_, "alignment_recovery", false);
    alignment_map_age_ = parameter_policy::startup<double>(node_, "alignment_max_map_age_sec", .35);
    alignment_ndt_age_ = parameter_policy::startup<double>(node_, "alignment_max_ndt_age_sec", .35);
    if (!(alignment_map_age_ > 0 && alignment_map_age_ <= .50 &&
          alignment_ndt_age_ > 0 && alignment_ndt_age_ <= .50))
        throw std::runtime_error("alignment input ages must be in (0, 0.50]");
    alignment_four_disks_ = parameter_policy::startup<bool>(node_, "alignment_four_disks", false);
    if (alignment_four_disks_ && !enable_start_alignment_)
        throw std::runtime_error("Four-disk alignment requires enable_start_alignment");
    alignment_allow_partial_unknown_ = parameter_policy::startup<bool>(
        node_, "alignment_allow_partial_unknown", false);
    if (alignment_allow_partial_unknown_ && !alignment_four_disks_)
        throw std::runtime_error("alignment_allow_partial_unknown requires alignment_four_disks");
    alignment_skip_unknown_ratio_ = parameter_policy::startup<bool>(
        node_, "alignment_skip_unknown_ratio", false);
    if (alignment_skip_unknown_ratio_ && !alignment_allow_partial_unknown_)
        throw std::runtime_error("alignment_skip_unknown_ratio requires alignment_allow_partial_unknown");
    enable_start_turn_arc_ = parameter_policy::startup<bool>(node_, "enable_start_turn_arc", false);
    enable_front_obstacle_auto_resume_ =
        parameter_policy::startup<bool>(node_, "enable_front_obstacle_auto_resume", false);
    use_footprint_pass_corridor_ = parameter_policy::startup<bool>(node_, "use_footprint_pass_corridor", false);
    front_obstacle_tracking_margin_m_ = parameter_policy::startup<double>(node_, "front_obstacle_tracking_margin_m", 0.18);
    if (front_obstacle_tracking_margin_m_ < 0.0 || front_obstacle_tracking_margin_m_ > 0.50)
        throw std::runtime_error("front_obstacle_tracking_margin_m must be in [0, 0.50] m");
    pass_corridor_side_margin_m_ = parameter_policy::startup<double>(node_, "pass_corridor_side_margin_m", 0.30);
    if (pass_corridor_side_margin_m_ < 0.0 || pass_corridor_side_margin_m_ > 1.0)
        throw std::runtime_error("pass_corridor_side_margin_m must be in [0, 1] m");
    front_obstacle_auto_resume_sec_ =
        parameter_policy::startup<double>(node_, "front_obstacle_auto_resume_sec", 1.5);
    if (front_obstacle_auto_resume_sec_ <= 0.0)
        throw std::runtime_error("front_obstacle_auto_resume_sec must be positive");
    if (enable_fallback || enable_start_turn_arc_ || enable_front_obstacle_auto_resume_ || enable_start_alignment_) {
        if (chassis_speed_topic.empty()) chassis_speed_topic = "/chassis/measured_twist";
        fallback_ndt_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/ndt_out/ndt_pose", rclcpp::QoS(1),
            [this](const geometry_msgs::msg::PoseStamped & msg) { FallbackNdtCallback(msg); });
    }
    if (enable_start_alignment_ && !enable_fallback)
        throw std::runtime_error("Start alignment requires the planner permission channel (enable_ins_gap_fallback)");
    if (enable_fallback) {
        fallback_pub_ = node_->create_publisher<NavigationFallback>("/local_planning/navigation_fallback", 1);
        heading_invalid_sub_ = node_->create_subscription<builtin_interfaces::msg::Time>(
            "/ins/heading_invalid", rclcpp::QoS(10),
            [this](const builtin_interfaces::msg::Time & stamp) { HeadingInvalidCallback(stamp); });
    }
    if (enable_front_obstacle_auto_resume_) {
        obstacle_ground_sub_ = node_->create_subscription<grid_map_msgs::msg::GridMap>(
            "/grid_cost_map/local_grid_map", 4, [this](const grid_map_msgs::msg::GridMap & msg) {
                grid_map::GridMap ground;
                if (msg.header.frame_id != "veh" ||
                    !grid_map::GridMapRosConverter::fromMessage(msg, ground, {"elevation_low"}, false, false) ||
                    !ground.exists("elevation_low")) return;
                obstacle_ground_frames_.push_back(std::move(ground));
                if (obstacle_ground_frames_.size() > 4) obstacle_ground_frames_.pop_front();
            });
    }
    const std::string local_map_topic = parameter_policy::startup<std::string>(node_, 
        "local_map_topic", "/grid_cost_map/local_occupancy_grid_map");
    PathSub = node_->create_subscription<nav_msgs::msg::Path>(
        global_planning_path_topic, rclcpp::QoS(1).transient_local().reliable(),
        [this](nav_msgs::msg::Path::ConstSharedPtr msg)
        {
            PathCallback(msg);
        });
    OdomSub = node_->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::QoS(1),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg)
        {
            OdomCallback(msg);
        });
    if (!chassis_speed_topic.empty()) {
        chassis_speed_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
            chassis_speed_topic, rclcpp::QoS(1),
            [this](const geometry_msgs::msg::TwistStamped & msg) { ChassisSpeedCallback(msg); });
    }
    LocalMapSub = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        local_map_topic, rclcpp::QoS(1),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
        {
            LocalMapCallback(msg);
        });
    obstacle_speed_limit_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/local_planning/obstacle_speed_limit", rclcpp::QoS(1));
    enable_terrain_trajectory_ = parameter_policy::startup<bool>(node_, "enable_terrain_trajectory", false);
    use_frenet_lattice_ = parameter_policy::startup<bool>(node_, "use_frenet_lattice", false);
    auto range = [&](const char * name, double value, double low, double high) {
        const double result = parameter_policy::startup<double>(node_, name, value);
        if (result < low || result > high) throw std::runtime_error(std::string(name) + " out of range");
        return result;
    };
    frenet_cfg_.layer1_length_m = range("frenet_layer1_length_m", 4.0, 1.5, 8.0);
    frenet_cfg_.layer2_length_m = range("frenet_layer2_length_m", 8.0, frenet_cfg_.layer1_length_m + 1.0, 14.0);
    frenet_cfg_.max_curvature = range("frenet_max_curvature", 1.2, 0.3, 3.0);
    frenet_cfg_.max_dkappa_ds = range("frenet_max_dkappa_ds", 4.0, 0.5, 20.0);
    frenet_cfg_.max_lateral_step_m = range("frenet_max_lateral_step_m", 2.4, 0.5, 6.0);
    frenet_cfg_.dkappa_weight = range("frenet_dkappa_weight", 0.10, 0.0, 10.0);
    frenet_cfg_.lateral_offsets = parameter_policy::startup<std::vector<double>>(
        node_, "frenet_lateral_offsets", frenet_cfg_.lateral_offsets);
    if (frenet_cfg_.lateral_offsets.empty() || frenet_cfg_.lateral_offsets.size() > 64 ||
        std::any_of(frenet_cfg_.lateral_offsets.begin(), frenet_cfg_.lateral_offsets.end(),
            [](double l) {return !std::isfinite(l) || std::abs(l) > 8.0;}))
        throw std::runtime_error("Expected 1 to 64 finite Frenet offsets in [-8, 8] m");
    terrain_cruise_speed_ = parameter_policy::startup<double>(node_, "terrain_cruise_speed_mps", 2.0);
    terrain_unknown_speed_ = parameter_policy::startup<double>(node_, "terrain_unknown_speed_mps", 0.30);
    terrain_unknown_fraction_threshold_ =
        parameter_policy::startup<double>(node_, "terrain_unknown_fraction_threshold", 0.25);
    if (!std::isfinite(terrain_unknown_fraction_threshold_) || terrain_unknown_fraction_threshold_ < 0.0 ||
        terrain_unknown_fraction_threshold_ > 1.0)
        throw std::runtime_error("terrain_unknown_fraction_threshold must be in [0, 1]");
    terrain_acceleration_ = parameter_policy::startup<double>(node_, "terrain_acceleration_mps2", 0.5);
    terrain_deceleration_ = parameter_policy::startup<double>(node_, "terrain_deceleration_mps2", 0.4);
    terrain_prediction_length_ = parameter_policy::startup<double>(node_, "terrain_prediction_length_m", 10.0);
    terrain_reaction_time_ = parameter_policy::startup<double>(node_, "terrain_reaction_time_sec", 0.30);
    terrain_max_lateral_acceleration_ =
        parameter_policy::startup<double>(node_, "terrain_lateral_acceleration_mps2", 0.8);
    terrain_speed_reduction_ = parameter_policy::startup<double>(node_, "terrain_speed_reduction", 0.85);
    terrain_speed_concavity_ = parameter_policy::startup<double>(node_, "terrain_speed_concavity", 0.0);
    if (!(terrain_speed_concavity_ >= -1.0 && terrain_speed_concavity_ <= 1.0))
        throw std::runtime_error("terrain_speed_concavity must be in [-1, 1]");
    terrain_offset_weight_ = parameter_policy::startup<double>(node_, "terrain_offset_weight", 0.18);
    terrain_time_weight_ = parameter_policy::startup<double>(node_, "terrain_time_weight", 0.20);
    terrain_risk_weight_ = parameter_policy::startup<double>(node_, "terrain_risk_weight", 3.0);
    terrain_unknown_weight_ = parameter_policy::startup<double>(node_, "terrain_unknown_weight", 1.5);
    terrain_switch_weight_ = parameter_policy::startup<double>(node_, "terrain_switch_weight", 0.25);
    terrain_envelope_delay_preview_ = parameter_policy::startup<bool>(node_, "terrain_envelope_delay_preview", false);
    terrain_clearance_weight_ = parameter_policy::startup<double>(node_, "terrain_clearance_weight", 0.0);
    terrain_clearance_margin_ = parameter_policy::startup<double>(node_, "terrain_clearance_margin_m", 0.60);
    terrain_curvature_weight_ = parameter_policy::startup<double>(node_, "terrain_curvature_weight", 0.0);
    terrain_optimal_speed_allocation_ = parameter_policy::startup<bool>(node_, "terrain_optimal_speed_allocation", false);
    terrain_consistency_weight_ = parameter_policy::startup<double>(node_, "terrain_consistency_weight", 0.0);
    terrain_switch_hysteresis_ = parameter_policy::startup<double>(node_, "terrain_switch_hysteresis", 0.0);
    enable_trajectory_stitching_ = parameter_policy::startup<bool>(node_, "enable_trajectory_stitching", false);
    terrain_publish_speed_profile_ = parameter_policy::startup<bool>(node_, "terrain_publish_speed_profile", false);
    for (const double value : {terrain_clearance_weight_, terrain_clearance_margin_, terrain_curvature_weight_,
                               terrain_consistency_weight_, terrain_switch_hysteresis_}) {
        if (!std::isfinite(value) || value < 0.0) throw std::runtime_error("Invalid terrain scoring parameter");
    }
    if (terrain_clearance_margin_ <= 0.0 || terrain_switch_hysteresis_ > 0.5)
        throw std::runtime_error("Invalid terrain clearance margin or switching hysteresis");
    enable_terrain_slope_constraints_ =
        parameter_policy::startup<bool>(node_, "enable_terrain_slope_constraints", false);
    const double max_roll = parameter_policy::startup<double>(node_, "terrain_max_roll_deg", 15.0);
    const double max_pitch = parameter_policy::startup<double>(node_, "terrain_max_pitch_deg", 20.0);
    terrain_roll_weight_ = parameter_policy::startup<double>(node_, "terrain_roll_weight", 0.0);
    terrain_pitch_weight_ = parameter_policy::startup<double>(node_, "terrain_pitch_weight", 0.0);
    terrain_slope_params_.brake_ref_mps2 =
        parameter_policy::startup<double>(node_, "terrain_slope_brake_ref_mps2", 2.0);
    terrain_slope_params_.climb_ref_mps2 =
        parameter_policy::startup<double>(node_, "terrain_slope_climb_ref_mps2", 3.0);
    for (const double v : {max_roll, max_pitch, terrain_roll_weight_, terrain_pitch_weight_,
                           terrain_slope_params_.brake_ref_mps2, terrain_slope_params_.climb_ref_mps2})
        if (!std::isfinite(v)) throw std::runtime_error("Non-finite terrain slope parameter");
    if (max_roll <= 0.0 || max_roll > 45.0 || max_pitch <= 0.0 || max_pitch > 45.0 ||
        terrain_roll_weight_ < 0.0 || terrain_pitch_weight_ < 0.0 ||
        terrain_slope_params_.brake_ref_mps2 <= 0.0 || terrain_slope_params_.climb_ref_mps2 <= 0.0)
        throw std::runtime_error("Invalid terrain slope constraint settings");
    terrain_slope_params_.max_roll_rad = max_roll * terrain_slope::kRadiansPerDegree;
    terrain_slope_params_.max_pitch_rad = max_pitch * terrain_slope::kRadiansPerDegree;
    if (enable_terrain_trajectory_ && enable_terrain_slope_constraints_) {
        terrain_normal_sub_ = node_->create_subscription<grid_map_msgs::msg::GridMap>(
            "/grid_cost_map/local_grid_map", rclcpp::QoS(2), [this](const grid_map_msgs::msg::GridMap & msg) {
                const std::vector<std::string> layers{"terrain_normal_x", "terrain_normal_y", "terrain_normal_z"};
                grid_map::GridMap parsed;
                has_terrain_normals_ = false;
                if (msg.header.frame_id != "veh" || msg.header.stamp.sec < 0 ||
                    msg.header.stamp.nanosec >= 1000000000 ||
                    !grid_map::GridMapRosConverter::fromMessage(msg, parsed, layers, false, false) ||
                    !std::all_of(layers.begin(), layers.end(), [&](const std::string & layer) {
                        return parsed.exists(layer);
                    })) return;
                terrain_normal_map_ = std::move(parsed);
                terrain_normal_stamp_ = msg.header.stamp;
                has_terrain_normals_ = true;
            });
    }
    if (enable_terrain_trajectory_) {
        if (!std::isfinite(terrain_prediction_length_) || terrain_prediction_length_ < 8.0 ||
            terrain_prediction_length_ > 15.0 || !std::isfinite(terrain_reaction_time_) ||
            terrain_reaction_time_ < 0.0 || terrain_reaction_time_ > 1.0)
            throw std::runtime_error("Invalid terrain prediction distance or reaction time");
        if (terrain_unknown_speed_ <= 0.0 || terrain_cruise_speed_ < terrain_unknown_speed_ ||
            terrain_acceleration_ <= 0.0 || terrain_deceleration_ <= 0.0 ||
            terrain_max_lateral_acceleration_ <= 0.0 || terrain_speed_reduction_ <= 0.0 ||
            terrain_speed_reduction_ >= 1.0 || terrain_offset_weight_ < 0.0 || terrain_time_weight_ < 0.0 ||
            terrain_risk_weight_ < 0.0 || terrain_unknown_weight_ < 0.0 || terrain_switch_weight_ < 0.0)
            throw std::runtime_error("Invalid terrain trajectory parameters");
        terrain_trajectory_pub_ = node_->create_publisher<common::msg::SpeedLimitedPath>(
            "/local_planning/speed_limited_path", rclcpp::QoS(1));
        if (terrain_publish_speed_profile_) {
            terrain_profiled_trajectory_pub_ = node_->create_publisher<common::msg::SpeedProfiledPath>(
                "/local_planning/speed_profiled_path", rclcpp::QoS(1));
        }
    }

    // 路径
    PathPdtPub = node_->create_publisher<nav_msgs::msg::Path>(
        "/local_planning/pdt_path_in_map", rclcpp::QoS(10));
    path_pdt_msg.header.frame_id = "map";

    PdtPathVehPub = node_->create_publisher<nav_msgs::msg::Path>("pdt_path_in_veh", rclcpp::QoS(10));
    path_pdt_veh_msg.header.frame_id = "veh";

    PathLocalVehPub = node_->create_publisher<nav_msgs::msg::Path>("local_path_in_veh", rclcpp::QoS(10));
    path_local_veh_msg.header.frame_id = "veh";

    OffsetRefPathVehPub = node_->create_publisher<nav_msgs::msg::Path>("offset_path_in_veh", rclcpp::QoS(10));
    offset_ref_path_veh_msg.header.frame_id = "veh";

    LocalPathClusterPub = node_->create_publisher<geometry_msgs::msg::PoseArray>(
        "offset_path_clusters", rclcpp::QoS(10));
    LocalPathCluster_msg.header.frame_id = "map";

    // 路径
    // Global input still requires >=3 points; a clipped terminal candidate
    // with two distinct points is a valid line and must remain predictable.
    Path_Size_min = 2;
    Path_Length_min = 0.2;

    // 旗标
    map_flag = false;
    path_flag = false;
    odom_flag = false;
    replan_by_new_path = false;

    // 碰撞检测
    collision_circle_spacing = parameter_policy::startup<float>(node_, "collision_circle_spacing", 0.325f);
    rear_collision_circle_spacing =
        parameter_policy::startup<float>(node_, "rear_collision_circle_spacing", collision_circle_spacing);
    OBS_DIS = parameter_policy::startup<float>(node_, "OBS_DIS", 0.30f);
    obs_path_len_min = parameter_policy::startup<float>(node_, "obs_path_len_min", 8.0f);
    obs_path_len_max = parameter_policy::startup<float>(node_, "obs_path_len_max", 12.0f);

    // 路径偏移
    OFFSET_NUM = parameter_policy::startup<int>(node_, "OFFSET_NUM", 21);
    OFFSET_DIS = parameter_policy::startup<float>(node_, "OFFSET_DIS", 0.4f);

    path_local_index = OFFSET_NUM;
    
    // 预瞄
    PRE_DIS = parameter_policy::startup<float>(node_, "PRE_DIS", 2.0f);
    u_weight = parameter_policy::startup<float>(node_, "u_weight", 0.35f);
    Pdt_len_max = parameter_policy::startup<int>(node_, "Pdt_len_max", 200);
    Pdt_len_min = parameter_policy::startup<int>(node_, "Pdt_len_min", 80);
    Pdt_len_step = parameter_policy::startup<int>(node_, "Pdt_len_step", 10);
    ANGLE_MIN = parameter_policy::startup<float>(node_, "ANGLE_MIN", 1e-4f);
    U_MIN = parameter_policy::startup<float>(node_, "U_MIN", 0.5f);
    W_MAX = parameter_policy::startup<float>(node_, "W_MAX", 0.55f);
    
    // 路径拟合
    Poly_Rank = 3;
    odom_timeout_sec_ = parameter_policy::startup<double>(node_, "odom_timeout_sec", 0.5);
    chassis_speed_timeout_sec_ = parameter_policy::startup<double>(node_, "chassis_speed_timeout_sec", 0.25);
    map_timeout_sec_ = parameter_policy::startup<double>(node_, "map_timeout_sec", 1.0);
    tf_timeout_sec_ = parameter_policy::startup<double>(node_, "tf_timeout_sec", 1.0);
    fallback_ndt_timeout_sec_ = parameter_policy::startup<double>(node_, "fallback_ndt_timeout_sec", 0.55);
    fallback_map_timeout_sec_ = parameter_policy::startup<double>(node_, "fallback_map_timeout_sec", 0.50);
    if (OFFSET_NUM < 1 || OFFSET_DIS <= 0 || Pdt_len_step <= 0 || Pdt_len_min < 3 ||
        Pdt_len_max < Pdt_len_min || PRE_DIS <= 0 || U_MIN <= 0 || W_MAX <= 0 ||
        OBS_DIS <= 0 || collision_circle_spacing <= 0 || rear_collision_circle_spacing < 0 ||
        odom_timeout_sec_ <= 0 || map_timeout_sec_ <= 0 || tf_timeout_sec_ <= 0)
        throw std::runtime_error("Invalid local planner parameters");
    const double finite_values[] = {collision_circle_spacing, rear_collision_circle_spacing, OBS_DIS, obs_path_len_min, obs_path_len_max,
        OFFSET_DIS, PRE_DIS, u_weight, ANGLE_MIN, U_MIN, W_MAX,
        odom_timeout_sec_, map_timeout_sec_, tf_timeout_sec_,
        fallback_ndt_timeout_sec_, fallback_map_timeout_sec_};
    for (double value : finite_values) if (!std::isfinite(value))
        throw std::runtime_error("Local planner parameters must be finite");
    if (fallback_ndt_timeout_sec_ < 0.20 || fallback_ndt_timeout_sec_ > 1.0 ||
        fallback_map_timeout_sec_ < 0.20 || fallback_map_timeout_sec_ > 1.0)
        throw std::runtime_error("Fallback NDT and map freshness limits must be in [0.20, 1.0] s");
    if (OFFSET_NUM > 1000 || obs_path_len_min <= 0 || obs_path_len_max < obs_path_len_min)
        throw std::runtime_error("Invalid local planner sampling or collision horizon");
    if (!std::isfinite(chassis_speed_timeout_sec_) || chassis_speed_timeout_sec_ <= 0)
        throw std::runtime_error("chassis_speed_timeout_sec must be finite and positive");
    if (enable_fallback && odom_timeout_sec_ >= kInsGapLimit)
        throw std::runtime_error("odom_timeout_sec must be below the 2 s INS fallback limit");
    enable_slow_curve_retry_ = parameter_policy::startup<bool>(node_, "enable_slow_curve_retry", false);
    slow_curve_max_k_ = range("slow_curve_max_curvature", 2.0, 0.3, 3.0);
    slow_curve_max_dk_ = range("slow_curve_max_dkappa_ds", 8.0, 0.5, 20.0);
    slow_curve_speed_ = range("slow_curve_speed_mps", 0.20, 0.05, 0.30);
    slow_curve_yaw_accel_ = range("slow_curve_yaw_accel_radps2", 0.30, 0.01, 0.30);
    if (enable_slow_curve_retry_ && (!UseFrenetTerrainMode() || !terrain_publish_speed_profile_ ||
        !terrain_envelope_delay_preview_ || slow_curve_max_k_ <= frenet_cfg_.max_curvature ||
        slow_curve_max_dk_ < frenet_cfg_.max_dkappa_ds))
        throw std::runtime_error("Slow curve retry needs Frenet terrain profiles, delay preview and extended limits");
    if (enable_slow_curve_retry_) {
        if (!(W_MAX > 0 && W_MAX <= 0.30f))
            throw std::runtime_error("Slow curve trial requires 0 < W_MAX <= 0.30 rad/s");
        curve_trajectory_pub_ = node_->create_publisher<common::msg::CurveProfiledPath>(
            "/local_planning/curve_profiled_path", rclcpp::QoS(1));
    }
    const double original_radius = OBS_DIS + std::max(collision_circle_spacing, rear_collision_circle_spacing)
        + front_obstacle_tracking_margin_m_ + 0.10;
    alignment_high_cost_radius_m_ = parameter_policy::startup<double>(
        node_, "alignment_high_cost_radius_m", original_radius);
    alignment_max_drift_m_ = parameter_policy::startup<double>(
        node_, "alignment_max_drift_m", alignment_four_disks_ ? 0.05 : 0.10);
    if (alignment_max_drift_m_ <= 0.0 || alignment_max_drift_m_ > (alignment_four_disks_ ? 0.50 : 0.10))
        throw std::runtime_error("alignment_max_drift_m must be positive and at most 0.50 m (0.10 m without four disks)");
    if (alignment_four_disks_) {
        if (alignment_high_cost_radius_m_ < 0.50)
            throw std::runtime_error("alignment_high_cost_radius_m must be at least 0.50 m");
        RCLCPP_INFO(node_->get_logger(),
            "Start alignment: four 0.30 m disks, high-cost radius %.3f m, drift limit %.3f m, allow_partial_unknown=%d skip_unknown_ratio=%d",
            alignment_high_cost_radius_m_, alignment_max_drift_m_, int(alignment_allow_partial_unknown_),
            int(alignment_skip_unknown_ratio_));
    }
    LocalPathCluster.resize(2 * OFFSET_NUM + 1);
    parameter_policy::reject_unused_overrides(node_);
}

/// @brief 获取局部地图后，进行数据保存，便于碰撞检测
/// @param msg 局部地图msg消息
void Lattice::LocalMapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
    map_flag = false;
    const auto & q = msg->info.origin.orientation;
    if (msg->header.frame_id != "veh" || msg->header.stamp.sec < 0 ||
        msg->header.stamp.nanosec >= 1000000000 || msg->info.height == 0 || msg->info.width == 0 ||
        static_cast<std::uint64_t>(msg->info.height) * msg->info.width > 10000000 ||
        msg->data.size() != static_cast<std::uint64_t>(msg->info.height) * msg->info.width ||
        !std::isfinite(msg->info.resolution) || msg->info.resolution <= 0 ||
        !std::isfinite(msg->info.origin.position.x) || !std::isfinite(msg->info.origin.position.y) ||
        !std::isfinite(q.x + q.y + q.z + q.w) || std::abs(q.x) + std::abs(q.y) + std::abs(q.z) > 1e-5 ||
        std::abs(std::abs(q.w) - 1.0) > 1e-5) { InvalidateTrajectory(); return; }
    map_received_ = std::chrono::steady_clock::now();
    map_stamp_ = msg->header.stamp;
    map_o_x = msg->info.origin.position.x;
    map_o_y = msg->info.origin.position.y;
    map_rows = msg->info.height;
    map_cols = msg->info.width;
    map_res = msg->info.resolution;
    if (enable_terrain_trajectory_) {
        if (std::any_of(msg->data.begin(), msg->data.end(), [](int value) {
                return value < terrain_cost::unknown || value > terrain_cost::lethal;
            })) {
            InvalidateTrajectory();
            return;
        }
        terrain_grid_ = msg->data;
    }

    const double resolution = msg->info.resolution;
    const double preview_half_width = OBS_DIS + 0.45;
    const bool recovery_limits = enable_terrain_trajectory_ || enable_front_obstacle_auto_resume_;
    const auto pass_corridor = scout_hardware::passCorridor(use_footprint_pass_corridor_,
        recovery_limits, OBS_DIS, collision_circle_spacing, rear_collision_circle_spacing,
        pass_corridor_side_margin_m_);
    const double nose_x = collision_circle_spacing + OBS_DIS;
    constexpr double preview_range = 9.0;
    constexpr double pass_range = 3.0;
    double nearest_ahead = std::numeric_limits<double>::max();
    bool close_side_obstacle = false;
    front_occupied_cells_.clear();
    front_occupied_index_.reset(map_rows, map_cols, msg->info.origin.position.x,
                                msg->info.origin.position.y, resolution);
    image_map.create(map_rows, map_cols, CV_8UC1);
    for (int i = 0; i < map_rows; i++)
    {
        const double y = msg->info.origin.position.y + i * resolution;
        for (int j = 0; j < map_cols; j++)
        {
            const auto cost = msg->data[i * map_cols + j];
            if (enable_terrain_trajectory_ ? cost >= terrain_cost::hard_min : cost > 50) {
                const double x = msg->info.origin.position.x + j * resolution;
                if (x + resolution > nose_x && x < preview_range &&
                    y < preview_half_width && y + resolution > -preview_half_width) {
                    nearest_ahead = std::min(nearest_ahead, x);
                }
                if ((enable_terrain_trajectory_ || cost == 100) && y < 1.5 && y + resolution > -1.5) {
                    if (x + resolution > collision_circle_spacing && x < 4.5) {
                        front_occupied_cells_.emplace_back(x, y);
                        front_occupied_index_.addCell(i, j, x, y);
                    }
                    if (scout_hardware::cellOverlapsPassCorridor(x, y, resolution, pass_corridor, pass_range)) {
                        close_side_obstacle = true;
                    }
                }
            }
            if (enable_terrain_trajectory_ ? cost < terrain_cost::hard_min : (cost >= 0 && cost <= 50))
            {
                image_map.at<uchar>(map_rows - 1 - i, j) = 255;//255 白色 可通行
            }
            else
            {
                image_map.at<uchar>(map_rows - 1 - i, j) = 0; // 0 黑色 不可通行
            }
        }
    }
    image_dis.create(map_rows, map_cols, CV_32FC1);
    cv::distanceTransform(image_map, image_dis, cv::DIST_L2, 5, CV_32FC1);

    double speed_limit = std::numeric_limits<double>::max();
    const double passing_speed = recovery_limits ? obstacle_passing_speed_ : 0.40;
    if (nearest_ahead < preview_range) {
        // Allow time for the chassis to slow before executing a lateral path.
        constexpr double approach_deceleration = 0.35;
        constexpr double response_time = 0.45;
        const double distance = std::max(0.0, nearest_ahead - nose_x - 1.7);
        const double response = response_time * approach_deceleration;
        speed_limit = std::max(passing_speed,
            std::sqrt(response * response + passing_speed * passing_speed +
                      2.0 * approach_deceleration * distance) - response);
    }
    const rclcpp::Time map_time(map_stamp_);
    // Stay at passing speed while the obstacle moves from ahead to alongside.
    // Require a short run of clear maps before accelerating on the way out.
    const bool maintain_side_limit = close_side_obstacle &&
        (recovery_limits || map_time < obstacle_pass_slow_until_);
    if (nearest_ahead < pass_range || maintain_side_limit) {
        obstacle_pass_slow_until_ = map_time +
            rclcpp::Duration::from_seconds(recovery_limits ? 1.0 : 0.50);
    }
    if (map_time < obstacle_pass_slow_until_ || map_time < obstacle_resume_slow_until_) {
        speed_limit = std::min(speed_limit, passing_speed);
    }
    PublishObstacleSpeedLimit(speed_limit);

    //--------------------------------------------------------------------------------------------
    // 打开下两段注释，可以查看二维栅格地图与二值化地图
    //--------------------------------------------------------------------------------------------

    // cv::Mat distShow;
    // distShow = cv::Mat::zeros(image_dis.size(), CV_8UC1); // 定义细化后的字符轮廓
    // for (int i = 0; i < image_dis.rows; i++)
    // {
    //     for (int j = 0; j < image_dis.cols; j++)
    //     {
    //         distShow.at<uchar>(i, j) = image_dis.at<float>(i, j);
    //     }
    // }
    // cv::normalize(distShow, distShow, 0, 255, cv::NORM_MINMAX); // 为了显示清晰，做了0~255归一化
    // static int cnt = 0;
    // if (++cnt % 20 == 0)
    // {
    //     cv::Mat file; 
    //     cv::hconcat(image_map, distShow, file);

    //     std::string name = "/home/brucesun/XG_ws/src/Planning/local_planning/img/" + std::to_string(cnt / 20) + ".png";
    //     cv::imwrite(name, file);
    //     std::cout << "saved \"" << name << "\" to files" << std::endl;
    // }
    

    // cv::imshow("img", image_map);
    // cv::imshow("dis", distShow);
    // cv::waitKey(0.1);

    map_flag = true;
}

void Lattice::PublishObstacleSpeedLimit(double limit)
{
    geometry_msgs::msg::TwistStamped message;
    message.header.frame_id = "veh";
    message.header.stamp = map_stamp_;
    message.twist.linear.x = limit;
    obstacle_speed_limit_pub_->publish(message);
}

/// @brief 将全局路径转存，供后续处理使用
/// @param msg 订阅的全局参考路径msg消息
void Lattice::PathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg)
{
    const bool same_goal = source_path_stamp_ == msg->header.stamp;
    if (!same_goal) {
        alignment_state_ = AlignmentState::Idle;
        alignment_paused_ = false;
        alignment_retries_ = 0;
        alignment_stationary_.clear();
        have_terrain_offset_ = false;
        previous_terrain_path_.clear();
        slow_curve_active_ = false;
        prev_frenet_l1_ = prev_frenet_l2_ = 0.0;
        selected_frenet_ref_.clear();
    }
    source_path_stamp_ = msg->header.stamp;
    if (!same_goal || terrain_switch_hysteresis_ == 0.0) path_local_index = OFFSET_NUM;
    std::vector<PathNode> candidate;
    if (msg->header.frame_id == "map" && msg->poses.size() >= 3) {
        candidate.reserve(msg->poses.size());
        for (const auto & pose : msg->poses) {
            PathNode point;
            point.x = pose.pose.position.x;
            point.y = pose.pose.position.y;
            if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
                candidate.clear();
                break;
            }
            if (candidate.empty() ||
                std::hypot(point.x - candidate.back().x, point.y - candidate.back().y) > 1e-4)
                candidate.push_back(point);
        }
    }
    // A same-goal reroute must not resurrect the previous slow solution.
    if (slow_curve_active_) previous_terrain_path_.clear();
    const bool previously_valid = path_flag && same_goal;
    path_flag = candidate.size() >= 3;
    path_ref.swap(candidate);
    start_turn_active_ = false;
    replan_by_new_path = path_flag;
    if (!previously_valid || !path_flag || alignment_state_ == AlignmentState::Turning ||
        alignment_state_ == AlignmentState::Settling) InvalidateTrajectory();
}

/// @brief 获得当前车辆位姿信息，确定车辆当前位置
/// @param msg 定位msg信息
void Lattice::OdomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
    const auto & stamp = msg->header.stamp;
    input_timing_->odom_received(stamp);
    // The status event can overtake a queued odometry message from before the gap.
    if (stamp.sec >= 0 && stamp.nanosec < 1000000000 &&
        rclcpp::Time(stamp) <= rclcpp::Time(heading_invalid_stamp_)) return;
    odom_flag = false;
    if (!std::isfinite(msg->twist.twist.linear.x)) {
        odom_recovery_count_ = 0;
        return;
    }
    geometry_msgs::msg::TransformStamped tfs;
    try
    {
        tfs = buffer_.lookupTransform("map", "veh", rclcpp::Time(0));
        state_now.x = tfs.transform.translation.x;
        state_now.y = tfs.transform.translation.y;
        state_now.yaw = tf2::getYaw(tfs.transform.rotation);
        state_now.w = std::isfinite(msg->twist.twist.angular.z) ? msg->twist.twist.angular.z : 0.0;
        if (!use_chassis_speed_normally_) state_now.u = msg->twist.twist.linear.x;
    }
    catch (const tf2::TransformException &e)
    {
        RCLCPP_ERROR(node_->get_logger(), "%s", e.what());
        odom_recovery_count_ = 0;
        return;
    }

    if (!std::isfinite(state_now.x + state_now.y + state_now.yaw)) {
        odom_recovery_count_ = 0;
        return;
    }
    odom_received_ = std::chrono::steady_clock::now();
    odom_stamp_ = msg->header.stamp;
    tf_stamp_ = tfs.header.stamp;
    if (fallback_pub_ && !AcceptFallbackOdom(*msg)) {
        odom_recovery_count_ = 0;
        return;
    }
    odom_flag = true;
    input_timing_->odom_accepted(msg->header.stamp);
}

void Lattice::ChassisSpeedCallback(const geometry_msgs::msg::TwistStamped & msg)
{
    // This planner predicts forward travel using a speed magnitude.
    const double speed = std::abs(msg.twist.linear.x);
    chassis_speed_valid_ = std::isfinite(speed) && speed <= std::numeric_limits<float>::max();
    start_turn_wheel_valid_ = chassis_speed_valid_ && msg.header.frame_id == "base_link" &&
        speed <= 3.0 && std::isfinite(msg.twist.angular.z) && std::abs(msg.twist.angular.z) <= 3.0;
    if (fallback_pub_ || enable_front_obstacle_auto_resume_) {
        chassis_speed_valid_ = start_turn_wheel_valid_;
        if (!chassis_speed_valid_) ins_gap_failed_ |= ins_gap_;
    }
    if (!chassis_speed_valid_) return;
    chassis_speed_ = static_cast<float>(speed);
    chassis_yaw_rate_ = msg.twist.angular.z;
    chassis_speed_stamp_ = msg.header.stamp;
    chassis_speed_received_ = std::chrono::steady_clock::now();
}
