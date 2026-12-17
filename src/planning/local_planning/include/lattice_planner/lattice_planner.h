#ifndef __LATTICE_PLANNER__
#define __LATTICE_PLANNER__

#include <memory>
#include "common/input_timing.hpp"
#include "common/msg/navigation_fallback.hpp"
#include "common/msg/speed_limited_path.hpp"
#include "common/msg/speed_profiled_path.hpp"
#include "common/msg/curve_profiled_path.hpp"
#include "lattice_planner/terrain_slope.hpp"
#include "lattice_planner/scout_hardware.hpp"
#include "lattice_planner/frenet_lattice.hpp"
#include <chrono>
#include <deque>
#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

#include <eigen3/Eigen/Dense>

#include <vector>

namespace nav_msgs
{
using Path = msg::Path;
using Odometry = msg::Odometry;
using OccupancyGrid = msg::OccupancyGrid;
}

namespace geometry_msgs
{
using Pose = msg::Pose;
using PoseArray = msg::PoseArray;
using PoseStamped = msg::PoseStamped;
using Point = msg::Point;
using TransformStamped = msg::TransformStamped;
}

class PathNode
{
public:
    float x{0}, y{0}, s{0}, phi{0}, c{0};
};

class VehState
{
public:
    float x{0}, y{0}, yaw{0}, u{0}, w{0};
};

class Lattice
{
public:
    explicit Lattice(const rclcpp::Node::SharedPtr & node);

    float RATE;
    bool LatticeFlag();
    bool InputsStillFresh() const;
    bool HandleStartAlignment();
    bool UseFrenetTerrainMode() const { return enable_terrain_trajectory_ && use_frenet_lattice_; }
    void BeginCycle() {input_timing_->begin_cycle();}
    void CallbacksFinished() {input_timing_->callbacks_finished();}
    void PublishInputTiming() {input_timing_->publish();}

    // publish
    void PubPdtPath();
    void PubPdtPath_Veh();
    void PubPathLocal_Veh();
    void PubOffsetRefPath_Veh();
    void PubLocalPathCluster();

    // 截取局部路径
    bool GetLocalPath();
    void InvalidateTrajectory();
    int FindNearPoint(std::vector<PathNode> &path, VehState &veh);
    void PathWorld2Veh(std::vector<PathNode> &path_w, std::vector<PathNode> &path_v);
    void PathVeh2World(std::vector<PathNode> &path_w, std::vector<PathNode> &path_v);

    // 在车辆坐标系下进行碰撞检测
    bool ObsCheck(std::vector<PathNode> &path, int near_index);
    bool WhetherReplan();
    void LocalPathOffset();

    void Trim(std::vector<PathNode> &path); // 路径修剪
    void Polyfit(std::vector<PathNode> &path); // 拟合

    // 生成预测轨迹
    void GenTrajectory();
    void Track(std::vector<PathNode> &path, int len);
    void TrackByArcLength(std::vector<PathNode> &path, const VehState * start_override = nullptr);
    void PredictPath(std::vector<PathNode> &path, int len, float target_arc,
                     const VehState * start_override = nullptr);
    void GenPathMsg();

private:
    friend struct CurveReplay;  // offline, independent-scan comparison
    bool SelectStartTurn();
    bool StartAlignmentSweepClear(bool * missing_coverage = nullptr) const;
    bool AlignmentStopped();
    bool alignment_recovery_{false}, alignment_paused_{false};
    double alignment_map_age_{.35}, alignment_ndt_age_{.35};
    unsigned alignment_retries_{0}, alignment_clear_frames_{0};
    int64_t alignment_first_clear_{0};
    std::chrono::steady_clock::time_point alignment_last_good_;
    int64_t alignment_last_clear_{0}, alignment_pause_stamp_{0};
    std::chrono::steady_clock::time_point alignment_pause_time_;
    std::deque<geometry_msgs::msg::PoseStamped> alignment_stationary_;
    bool enable_start_alignment_{false};
    bool alignment_four_disks_{false};
    bool alignment_allow_partial_unknown_{false};
    bool alignment_skip_unknown_ratio_{false};
    double alignment_max_drift_m_{0.05};
    double alignment_high_cost_radius_m_{0.0};
    enum class AlignmentState { Idle, Turning, Settling, Done, Aborted };
    AlignmentState alignment_state_{AlignmentState::Idle};
    geometry_msgs::msg::PoseStamped alignment_target_;
    std::chrono::steady_clock::time_point alignment_started_, alignment_settling_;
    bool KeepStartTurn();
    bool StartTurnSweepClear(
        const std::vector<PathNode> & path, std::size_t first,
        bool check_tracking_margin = false) const;
    bool FootprintBlocked(float x, float y, float yaw) const;
    struct TerrainProfile {
        double speed{0.0};
        double speed_cap{}, acceleration_cap{};
        double cost{0.0};
        std::vector<float> s, speeds, curvatures;
    };
    TerrainProfile EvaluateTerrain(const std::vector<PathNode> & path, std::size_t first,
                                   bool include_profile = false, bool slow_curve = false,
                                   bool continuing = false) const;
    bool SlowCurveMotionAllowed(double speed_cap, bool continuing) const;
    double SlowCurveStartK(bool continuing);
    bool TryContinueSlowCurve(double start_k);
    void FrenetWorldToVehicle(std::vector<PathNode> & world, std::vector<PathNode> & vehicle);
    bool ComputeStitchPlan(VehState & plan_start, std::vector<PathNode> & prefix,
                           double * stitch_kappa = nullptr) const;
    std::vector<PathNode> previous_terrain_path_;
    bool terrain_envelope_delay_preview_{false}, terrain_optimal_speed_allocation_{false};
    bool enable_trajectory_stitching_{false}, terrain_publish_speed_profile_{false};
    double terrain_clearance_weight_, terrain_clearance_margin_, terrain_curvature_weight_;
    double terrain_consistency_weight_, terrain_switch_hysteresis_;
    bool enable_terrain_slope_constraints_{false};
    terrain_slope::SlopeParams terrain_slope_params_;
    double terrain_roll_weight_{0.0}, terrain_pitch_weight_{0.0};
    rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr terrain_normal_sub_;
    grid_map::GridMap terrain_normal_map_;
    builtin_interfaces::msg::Time terrain_normal_stamp_;
    bool has_terrain_normals_{false};
    bool SelectTerrainTrajectory();
    bool SelectFrenetTrajectory();
    frenet_lattice::EdgeEval EvaluateFrenetEdgeQuick(
        const std::vector<frenet_lattice::CartesianPoint> & seg, double target_l, bool is_layer2) const;
    bool use_frenet_lattice_{false};
    frenet_lattice::PlanConfig frenet_cfg_;
    bool enable_slow_curve_retry_{false}, slow_curve_active_{false};
    double slow_curve_max_k_{}, slow_curve_max_dk_{}, slow_curve_speed_{}, slow_curve_yaw_accel_{};
    double prev_frenet_l1_{0.0}, prev_frenet_l2_{0.0};
    std::vector<PathNode> selected_frenet_ref_;
    bool PublishSpeedLimitedPath();
    rclcpp::Publisher<common::msg::CurveProfiledPath>::SharedPtr curve_trajectory_pub_;
    bool enable_terrain_trajectory_{false};
    double terrain_cruise_speed_, terrain_unknown_speed_;
    double terrain_unknown_fraction_threshold_{0.25};
    double terrain_acceleration_, terrain_deceleration_, terrain_max_lateral_acceleration_;
    double terrain_prediction_length_, terrain_reaction_time_;
    double terrain_speed_concavity_{0.0};
    double terrain_speed_reduction_, terrain_offset_weight_, terrain_time_weight_;
    double terrain_risk_weight_, terrain_unknown_weight_, terrain_switch_weight_;
    bool have_terrain_offset_{false};
    builtin_interfaces::msg::Time terrain_plan_map_stamp_;
    rclcpp::Publisher<common::msg::SpeedLimitedPath>::SharedPtr terrain_trajectory_pub_;
    rclcpp::Publisher<common::msg::SpeedProfiledPath>::SharedPtr terrain_profiled_trajectory_pub_;
    bool enable_start_turn_arc_{false};
    bool start_turn_active_{false};
    bool start_turn_wheel_valid_{false};
    builtin_interfaces::msg::Time start_turn_attempted_goal_;
    std::size_t start_turn_progress_{0};
    float start_turn_merge_s_{0.0f};
    std::chrono::steady_clock::time_point start_turn_started_;

    // subscribe
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr PathSub;
    void PathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg);
    bool path_flag;
    bool replan_by_new_path;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr OdomSub;
    void OdomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
    bool odom_flag;

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_speed_sub_;
    void ChassisSpeedCallback(const geometry_msgs::msg::TwistStamped & msg);
    bool use_chassis_speed_normally_{false};
    bool chassis_speed_valid_{false};
    float chassis_speed_{0.0f};
    double chassis_speed_timeout_sec_;
    builtin_interfaces::msg::Time chassis_speed_stamp_;
    std::chrono::steady_clock::time_point chassis_speed_received_;
    double chassis_yaw_rate_{0.0};

    using NavigationFallback = common::msg::NavigationFallback;
    static constexpr double kInsGapLimit = 2.0;
    rclcpp::Publisher<NavigationFallback>::SharedPtr fallback_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr fallback_ndt_sub_;
    rclcpp::Subscription<builtin_interfaces::msg::Time>::SharedPtr heading_invalid_sub_;
    geometry_msgs::msg::PoseStamped fallback_ndt_;
    std::chrono::steady_clock::time_point fallback_ndt_received_, confirmed_odom_received_;
    builtin_interfaces::msg::Time confirmed_odom_stamp_, recovery_odom_stamp_, normal_goal_stamp_;
    builtin_interfaces::msg::Time heading_invalid_stamp_;
    int continuous_ndt_count_{0}, odom_recovery_count_{0};
    bool have_confirmed_odom_{false}, have_normal_path_{false};
    bool ins_gap_{false}, ins_gap_failed_{false};
    void FallbackNdtCallback(const geometry_msgs::msg::PoseStamped & msg);
    void HeadingInvalidCallback(const builtin_interfaces::msg::Time & stamp);
    bool AcceptFallbackOdom(const nav_msgs::msg::Odometry & msg);
    double InputTimeRemaining(const builtin_interfaces::msg::Time & stamp,
        std::chrono::steady_clock::time_point received, double limit) const;
    double FallbackTimeRemaining() const;
    void PublishNavigationMode(uint8_t mode);
    
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr LocalMapSub;
    void LocalMapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
    bool map_flag;
    std::vector<std::pair<double, double>> front_occupied_cells_;
    scout_hardware::FrontOccupiedIndex front_occupied_index_;
    double front_obstacle_tracking_margin_m_{0.18};
    bool FrontHardCellIntersectsCircle(double px, double py, double margin,
        std::vector<std::pair<double, double>> * occupied_cells = nullptr) const;
    bool FrontObstacleInStoppingSweep(double speed, double yaw_rate,
        std::vector<std::pair<double, double>> * occupied_cells = nullptr) const;
    bool FrontObstacleStopsNavigation(double speed, double yaw_rate, bool resume_inputs_fresh);
    void RememberStoppingObstacles(const std::vector<std::pair<double, double>> & cells);
    bool StoppingObstaclesObservedClear() const;
    bool AuthorizeObstacleResume();
    void ResetObstacleStop();
    static constexpr double obstacle_passing_speed_ = 0.40;
    bool enable_front_obstacle_auto_resume_{false};
    bool use_footprint_pass_corridor_{false};
    double pass_corridor_side_margin_m_{0.30};
    double front_obstacle_auto_resume_sec_;
    std::deque<grid_map::GridMap> obstacle_ground_frames_;
    rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr obstacle_ground_sub_;
    std::vector<grid_map::Position> stopping_obstacles_in_map_;
    bool stopping_observations_valid_{true};
    rclcpp::Time recovery_clear_since_{0, 0, RCL_ROS_TIME};
    rclcpp::Time recovery_last_map_{0, 0, RCL_ROS_TIME};
    rclcpp::Time front_obstacle_stop_until_{0, 0, RCL_ROS_TIME};
    rclcpp::Time front_obstacle_rearm_after_{0, 0, RCL_ROS_TIME};
    rclcpp::Time obstacle_resume_slow_until_{0, 0, RCL_ROS_TIME};
    rclcpp::Time obstacle_pass_slow_until_{0, 0, RCL_ROS_TIME};
    void PublishObstacleSpeedLimit(double limit);
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr obstacle_speed_limit_pub_;
    double odom_timeout_sec_, map_timeout_sec_, tf_timeout_sec_;
    double fallback_ndt_timeout_sec_{0.55}, fallback_map_timeout_sec_{0.50};
    std::chrono::steady_clock::time_point odom_received_, map_received_;
    builtin_interfaces::msg::Time odom_stamp_, map_stamp_, tf_stamp_, source_path_stamp_;
    
    // publish
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr PathPdtPub;
    nav_msgs::msg::Path path_pdt_msg;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr PdtPathVehPub;
    nav_msgs::msg::Path path_pdt_veh_msg;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr PathLocalVehPub;
    nav_msgs::msg::Path path_local_veh_msg;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr OffsetRefPathVehPub;
    nav_msgs::msg::Path offset_ref_path_veh_msg;

    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr LocalPathClusterPub;
    geometry_msgs::msg::PoseArray LocalPathCluster_msg;

    // tf
    rclcpp::Node::SharedPtr node_;
    std::unique_ptr<navigation_diagnostics::InputTiming> input_timing_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;

    // 地图
    cv::Mat image_map; // 二值化地图
    cv::Mat image_dis; // 距离地图
    std::vector<int8_t> terrain_grid_;
    int map_rows, map_cols; // 地图行数、列数
    float map_o_x, map_o_y; // 原点
    float map_res; // 分辨率

    // 路径
    std::vector<PathNode> path_ref;
    int near_index_ref_path;
    std::vector<PathNode> path_local, path_local_veh;
    std::vector<PathNode> path_pdt, path_pdt_veh;
    std::vector<std::vector<PathNode>> LocalPathCluster;
    int Path_Size_min;
    float Path_Length_min;

    // 车辆状态
    VehState state_now;

    // 碰撞检测
    float OBS_DIS; // 三圆碰撞检测半径（米）
    float obs_path_len_min;
    float obs_path_len_max;

    // 路径偏移
    int OFFSET_NUM; // 一侧偏移个数
    float OFFSET_DIS; // 每次偏移距离

    // 路径拟合
    int Poly_Rank;
    Eigen::MatrixXd S; // 指数项矩阵
    Eigen::VectorXd A, B, P; // 系数列向量, 路点横/纵坐标列向量

    // 预瞄
    float collision_circle_spacing; // 前圆中心相对车体中心的前向偏移，非轴距
    float rear_collision_circle_spacing; // 后圆中心相对车体中心的后向偏移（米，>=0）
    float PRE_DIS; // 基础预瞄距离
    float u_weight;
    int Pdt_len_max;  // 最大预测点数
    int Pdt_len_min;  // 最少预测点数
    int Pdt_len_step; // 预测点数步长
    float ANGLE_MIN;  // 角速度死区
    float U_MIN;
    float W_MAX;

    // 下标
    int path_local_index; // 局部路径下标
};

#endif // __LATTICE_PLANNER__
