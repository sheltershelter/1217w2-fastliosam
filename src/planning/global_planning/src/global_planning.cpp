#include "common/parameter_policy.hpp"
#include "common/terrain_cost.hpp"
#include "global_planning/global_planning.h"
#include <cmath>
#include <stdexcept>


/// @brief 完成全局规划的初始化。设定ros相关的话题内容；设定选用的规划器以及对应的参数
/// @param node ros节点
GlobalPlanning::GlobalPlanning(const rclcpp::Node::SharedPtr & node)
: node_(node), buffer_(node_->get_clock()), listener_(buffer_, node_)
{
    // 话题参数初始化
    input_map_topic_ = parameter_policy::startup<std::string>(node_, 
        "input_map_topic", "/grid_cost_map/global_occupancy_grid_map");
    const auto terrain_map_topic = parameter_policy::startup<std::string>(
        node_, "input_terrain_map_topic", "");
    input_goal_topic_ = parameter_policy::startup<std::string>(node_, 
        "input_goal_topic", "/move_base_simple/goal");
    output_processed_map_topic_ = parameter_policy::startup<std::string>(node_, 
        "output_processed_map_topic", "processed_map");
    output_path_topic_ = parameter_policy::startup<std::string>(node_, 
        "output_path_topic", "/global_planning/path");
    output_auxiliary_info_topic_ = parameter_policy::startup<std::string>(node_, 
        "output_auxiliary_info_topic", "auxiliary_info");
    info_flag_ = parameter_policy::startup<bool>(node_, "info_flag", true);
    save_flag_ = parameter_policy::startup<bool>(node_, "save_flag", false);
    save_dir_path_ = parameter_policy::startup<std::string>(node_, "save_dir_path", "");

    tf_timeout_sec_ = parameter_policy::startup<double>(node_, "tf_timeout_sec", 1.0);
    if (!std::isfinite(tf_timeout_sec_) || tf_timeout_sec_ <= 0)
        throw std::runtime_error("tf_timeout_sec must be positive");
    const auto map_qos = rclcpp::QoS(1).transient_local().reliable();
    if (terrain_map_topic.empty()) {
        sub_map_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
            input_map_topic_, map_qos,
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { receive_base_map(*msg, nullptr); });
    } else {
        sub_terrain_map_ = node_->create_subscription<common::msg::GlobalTerrainCost>(
            terrain_map_topic, map_qos,
            [this](common::msg::GlobalTerrainCost::ConstSharedPtr msg) {
                receive_base_map(msg->baseline, &msg->clearance_costs);
            });
    }
    sub_goal_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        input_goal_topic_, rclcpp::QoS(1),
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
        {
            set_goal(msg);
        });
    auto transient_qos = rclcpp::QoS(1).transient_local().reliable();
    pub_processed_map_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
        output_processed_map_topic_, transient_qos);
    pub_path_ = node_->create_publisher<nav_msgs::msg::Path>(
        output_path_topic_, rclcpp::QoS(1).transient_local().reliable());
    pub_auxiliary_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        output_auxiliary_info_topic_, transient_qos);

    // 规划器初始化
    planner_name_ = parameter_policy::startup<std::string>(node_, "planner_name", "TSHAstar");
    enable_continuous_terrain_ =
        parameter_policy::startup<bool>(node_, "enable_continuous_terrain", false);
    enable_global_obstacle_replan_ =
        parameter_policy::startup<bool>(node_, "enable_global_obstacle_replan", false);
    obstacle_replan_goal_stop_distance_ =
        parameter_policy::startup<double>(node_, "obstacle_replan_goal_stop_distance_m", 1.0);
    if (!std::isfinite(obstacle_replan_goal_stop_distance_) || obstacle_replan_goal_stop_distance_ < 0.0)
        throw std::runtime_error("Invalid obstacle replan goal stop distance");
    if (enable_global_obstacle_replan_ && planner_name_ != "TSHAstar")
        throw std::runtime_error("Global obstacle replanning requires TSHAstar");
    if (enable_global_obstacle_replan_) {
        sub_local_map_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/grid_cost_map/local_occupancy_grid_map", rclcpp::QoS(4),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { receive_local_map(msg); });
        sub_local_ground_ = node_->create_subscription<grid_map_msgs::msg::GridMap>(
            "/grid_cost_map/local_grid_map", rclcpp::QoS(4),
            [this](const grid_map_msgs::msg::GridMap & msg) {
                grid_map::GridMap ground;
                if (msg.header.frame_id != "veh" ||
                    !grid_map::GridMapRosConverter::fromMessage(msg, ground, {"elevation_low"}, false, false) ||
                    !ground.exists("elevation_low")) return;
                ground_frames_.push_back(std::move(ground));
                if (ground_frames_.size() > 6) ground_frames_.pop_front();
            });
        sub_wheel_speed_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
            "/chassis/measured_twist", 1, [this](const geometry_msgs::msg::TwistStamped & msg) {
                wheel_speed_ = msg;
            });
        sub_local_path_ = node_->create_subscription<nav_msgs::msg::Path>(
            "/local_planning/pdt_path_in_map", 1, [this](const nav_msgs::msg::Path & msg) {
                checked_local_path_ = msg;
                local_path_received_ = node_->now();
            });
        pub_replan_speed_limit_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/global_planning/replan_speed_limit", transient_qos);
        live_obstacle_timer_ = node_->create_wall_timer(std::chrono::milliseconds(40),
            [this]() { update_live_obstacles(); });
    }
    if (enable_continuous_terrain_ && planner_name_ != "TSHAstar")
        throw std::runtime_error("Continuous terrain requires TSHAstar for global planning");
    if (!terrain_map_topic.empty() && planner_name_ != "TSHAstar")
        throw std::runtime_error("input_terrain_map_topic requires TSHAstar");
    if (planner_name_ == "TSHAstar")
    {
        TSHAstar::TSHAstarParams p;
        p.map.continuous_terrain = enable_continuous_terrain_;
        p.map.retry_corridors = parameter_policy::startup<bool>(node_, "enable_corridor_retry", false);
        p.map.soft_curvature = parameter_policy::startup<bool>(node_, "enable_soft_curvature_retry", false);
        p.map.recovery_max_curvature = parameter_policy::startup<double>(node_, "recovery_max_curvature", 1.2);
        p.map.KERNEL_SIZE                               = parameter_policy::startup<int>(node_, "TSHAstar/map/KERNEL_SIZE", 15);
        p.map.EXPANDED_K                                = parameter_policy::startup<double>(node_, "TSHAstar/map/EXPANDED_K", 1.3);
        p.map.EXPANDED_MIN_THRESHOLD                    = parameter_policy::startup<int>(node_, "TSHAstar/map/EXPANDED_MIN_THRESHOLD", 0);
        p.map.EXPANDED_MAX_THRESHOLD                    = parameter_policy::startup<int>(node_, "TSHAstar/map/EXPANDED_MAX_THRESHOLD", 100);
        p.map.COST_THRESHOLD                            = parameter_policy::startup<int>(node_, "TSHAstar/map/COST_THRESHOLD", 10);
        p.map.OBSTACLE_THRESHOLD                        = parameter_policy::startup<int>(node_, "TSHAstar/map/OBSTACLE_THRESHOLD", 100);
        p.search.path_search.NEIGHBOR_TYPE              = static_cast<TSHAstar::NeighborType>(
                                                          parameter_policy::startup<int>(node_, "TSHAstar/search/path_search/NEIGHBOR_TYPE", 1));
        p.search.path_search.HEURISTICS_TYPE            = static_cast<TSHAstar::HeuristicsType>(
                                                          parameter_policy::startup<int>(node_, "TSHAstar/search/path_search/HEURISTICS_TYPE", 2));
        p.search.path_search.TRAV_COST_K                = parameter_policy::startup<double>(node_, "TSHAstar/search/path_search/TRAV_COST_K", 2.0);
        p.search.path_search.TURN_COST_STRAIGHT         = parameter_policy::startup<double>(node_, "TSHAstar/search/path_search/TURN_COST_STRAIGHT", 1.0);
        p.search.path_search.TURN_COST_SLANT            = parameter_policy::startup<double>(node_, "TSHAstar/search/path_search/TURN_COST_SLANT", 1.4);
        p.search.path_search.TURN_COST_VERTICAL         = parameter_policy::startup<double>(node_, "TSHAstar/search/path_search/TURN_COST_VERTICAL", 2.0);
        p.search.path_search.TURN_COST_REVERSE_SLANT    = parameter_policy::startup<double>(node_, "TSHAstar/search/path_search/TURN_COST_REVERSE_SLANT", 3.0);
        p.search.path_simplification.PATH_SIMPLIFICATION_TYPE = static_cast<TSHAstar::PathSimplificationType>(
                                                          parameter_policy::startup<int>(node_, "TSHAstar/search/path_simplification/PATH_SIMPLIFICATION_TYPE", 3));
        p.search.path_simplification.DISTANCE_THRESHOLD = parameter_policy::startup<double>(node_, "TSHAstar/search/path_simplification/DISTANCE_THRESHOLD", 1.5);
        p.search.path_simplification.ANGLE_THRESHOLD    = parameter_policy::startup<double>(node_, "TSHAstar/search/path_simplification/ANGLE_THRESHOLD", 0.17);
        p.search.path_simplification.OBSTACLE_THRESHOLD = parameter_policy::startup<int>(node_, "TSHAstar/search/path_simplification/OBSTACLE_THRESHOLD", 70);
        p.search.path_simplification.LINE_WIDTH         = parameter_policy::startup<double>(node_, "TSHAstar/search/path_simplification/LINE_WIDTH", 1.0);
        p.search.path_simplification.MAX_INTAVAL        = parameter_policy::startup<double>(node_, "TSHAstar/search/path_simplification/MAX_INTAVAL", 8.0);
        p.search.path_smooth.PATH_SMOOTH_TYPE           = static_cast<TSHAstar::PathSmoothType>(
                                                          parameter_policy::startup<int>(node_, "TSHAstar/search/path_smooth/PATH_SMOOTH_TYPE", 1));
        p.search.path_smooth.T_STEP                     = parameter_policy::startup<double>(node_, "TSHAstar/search/path_smooth/T_STEP", 0.0005);
        p.search.path_optimization.S_INTERVAL           = parameter_policy::startup<double>(node_, "TSHAstar/search/path_optimization/S_INTERVAL", 4.0);
        p.search.path_optimization.REF_WEIGTH_SMOOTH    = parameter_policy::startup<double>(node_, "TSHAstar/search/path_optimization/REF_WEIGTH_SMOOTH", 100.0);
        p.search.path_optimization.REF_WEIGTH_LENGTH    = parameter_policy::startup<double>(node_, "TSHAstar/search/path_optimization/REF_WEIGTH_LENGTH", 1.0);
        p.search.path_optimization.REF_WEIGTH_DEVIATION = parameter_policy::startup<double>(node_, "TSHAstar/search/path_optimization/REF_WEIGTH_DEVIATION", 50.0);
        p.search.path_optimization.REF_BUFFER_DISTANCE  = parameter_policy::startup<double>(node_, "TSHAstar/search/path_optimization/REF_BUFFER_DISTANCE", 1.0);
        p.sample.path_sample.LONGITUDIAL_SAMPLE_SPACING = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_sample/LONGITUDIAL_SAMPLE_SPACING", 0.5); 
        p.sample.path_sample.LATERAL_SAMPLE_SPACING     = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_sample/LATERAL_SAMPLE_SPACING", 0.5); 
        p.sample.path_sample.LATERAL_SAMPLE_RANGE       = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_sample/LATERAL_SAMPLE_RANGE", 10.0); 
        p.sample.path_dp.COLLISION_DISTANCE             = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_dp/COLLISION_DISTANCE", 1.2); 
        obstacle_replan_clearance_ = p.sample.path_dp.COLLISION_DISTANCE;
        if (enable_global_obstacle_replan_ &&
            (!std::isfinite(obstacle_replan_clearance_) || obstacle_replan_clearance_ <= 0.0))
            throw std::runtime_error("Invalid obstacle replan clearance");
        p.sample.path_dp.WARNING_DISTANCE               = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_dp/WARNING_DISTANCE", 5.0); 
        p.sample.path_dp.BOUND_CHECK_INTERVAL           = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_dp/BOUND_CHECK_INTERVAL", 0.3); 
        p.sample.path_dp.WEIGHT_OFFSET                  = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_dp/WEIGHT_OFFSET", 50.0); 
        p.sample.path_dp.WEIGHT_OBSTACLE                = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_dp/WEIGHT_OBSTACLE", 100.0); 
        p.sample.path_dp.WEIGHT_ANGLE_CHANGE            = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_dp/WEIGHT_ANGLE_CHANGE", 1000.0); 
        p.sample.path_dp.WEIGHT_ANGLE_DIFF              = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_dp/WEIGHT_ANGLE_DIFF", 1.0); 
        p.sample.path_qp.WEIGHT_L                       = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_L", 1.0);
        p.sample.path_qp.WEIGHT_DL                      = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_DL", 100.0);
        p.sample.path_qp.WEIGHT_DDL                     = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_DDL", 1000.0);
        p.sample.path_qp.WEIGHT_DDDL                    = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_DDDL", 7000.0);
        p.sample.path_qp.WEIGHT_CENTER                  = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_CENTER", 0.6);
        p.sample.path_qp.WEIGHT_END_STATE_L             = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_END_STATE_L", 10.0);
        p.sample.path_qp.WEIGHT_END_STATE_DL            = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_END_STATE_DL", 50.0);
        p.sample.path_qp.WEIGHT_END_STATE_DDL           = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/WEIGHT_END_STATE_DDL", 500.0);
        p.sample.path_qp.DL_LIMIT                       = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/DL_LIMIT", 2.0);
        p.sample.path_qp.VEHICLE_KAPPA_MAX              = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/VEHICLE_KAPPA_MAX", 0.5);
        p.sample.path_qp.CENTER_DEVIATION_THRESHOLD     = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/CENTER_DEVIATION_THRESHOLD", 2.2);
        p.sample.path_qp.CENTER_BOUNDS_THRESHOLD        = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/CENTER_BOUNDS_THRESHOLD", 3.2);
        p.sample.path_qp.CENTER_OBS_COEFFICIENT         = parameter_policy::startup<double>(node_, "TSHAstar/sample/path_qp/CENTER_OBS_COEFFICIENT", 10.0);
        const auto & qp=p.sample.path_qp;
        for(double weight:{qp.WEIGHT_L,qp.WEIGHT_DL,qp.WEIGHT_DDL,qp.WEIGHT_DDDL,
                           qp.WEIGHT_CENTER,qp.WEIGHT_END_STATE_L,qp.WEIGHT_END_STATE_DL,
                           qp.WEIGHT_END_STATE_DDL,qp.CENTER_DEVIATION_THRESHOLD,
                           qp.CENTER_BOUNDS_THRESHOLD,qp.CENTER_OBS_COEFFICIENT})
            if(weight<0) throw std::runtime_error("QP weights and centering thresholds must be nonnegative");
        if(qp.WEIGHT_L<=0 || qp.DL_LIMIT<=0 || qp.VEHICLE_KAPPA_MAX<=0)
            throw std::runtime_error("QP lateral weight and derivative/curvature limits must be positive");
        planner_ = new TSHAstar;
        planner_->initParams(p);
    }
    else if (planner_name_ == "Astar")
    {
        Astar::AstarParams p;
        p.map.OBSTACLE_THRESHOLD                 = parameter_policy::startup<int>(node_, "Astar/map/OBSTACLE_THRESHOLD", 50);
        p.cost_function.HEURISTICS_TYPE          = static_cast<Astar::HeuristicsType>(
                                                   parameter_policy::startup<int>(node_, "Astar/cost_function/HEURISTICS_TYPE", 2));
        planner_ = new Astar;
        planner_->initParams(p);
    }
    else if (planner_name_ == "RRT")
    {
        RRT::RRTParams p;
        p.map.OBSTACLE_THRESHOLD                 = parameter_policy::startup<int>(node_, "RRT/map/OBSTACLE_THRESHOLD", 50);
        p.sample.ITERATOR_TIMES                  = parameter_policy::startup<int>(node_, "RRT/sample/ITERATOR_TIMES", 100000);
        p.sample.GOAL_SAMPLE_RATE                = parameter_policy::startup<double>(node_, "RRT/sample/GOAL_SAMPLE_RATE", 0.1);
        p.sample.GOAL_DIS_TOLERANCE              = parameter_policy::startup<double>(node_, "RRT/sample/GOAL_DIS_TOLERANCE", 2.0);
        p.sample.STEP_SIZE                       = parameter_policy::startup<double>(node_, "RRT/sample/STEP_SIZE", 3.0);
        planner_ = new RRT;
        planner_->initParams(p);
    }
    else if (planner_name_ == "RRTstar")
    {
        RRTstar::RRTstarParams p;
        p.map.OBSTACLE_THRESHOLD                 = parameter_policy::startup<int>(node_, "RRTstar/map/OBSTACLE_THRESHOLD", 50);
        p.sample.ITERATOR_TIMES                  = parameter_policy::startup<int>(node_, "RRTstar/sample/ITERATOR_TIMES", 100000);
        p.sample.GOAL_SAMPLE_RATE                = parameter_policy::startup<double>(node_, "RRTstar/sample/GOAL_SAMPLE_RATE", 0.1);
        p.sample.GOAL_DIS_TOLERANCE              = parameter_policy::startup<double>(node_, "RRTstar/sample/GOAL_DIS_TOLERANCE", 2.0);
        p.sample.STEP_SIZE                       = parameter_policy::startup<double>(node_, "RRTstar/sample/STEP_SIZE", 3.0);
        p.sample.NEAR_DIS                        = parameter_policy::startup<double>(node_, "RRTstar/sample/NEAR_DIS", 10.0);
        planner_ = new RRTstar;
        planner_->initParams(p);
    }
    else if (planner_name_ == "GA")
    {
        GA::GAParams p;
        p.map.OBSTACLE_THRESHOLD                 = parameter_policy::startup<int>(node_, "GA/map/OBSTACLE_THRESHOLD", 50);
        p.optimization.GENERATION_SIZE           = parameter_policy::startup<int>(node_, "GA/optimization/GENERATION_SIZE", 200);
        p.optimization.POPULATION_SIZE           = parameter_policy::startup<int>(node_, "GA/optimization/POPULATION_SIZE", 50);
        p.optimization.CHROMOSOME_SIZE           = parameter_policy::startup<int>(node_, "GA/optimization/CHROMOSOME_SIZE", 10);
        p.optimization.CROSSOVER_RATE            = parameter_policy::startup<double>(node_, "GA/optimization/CROSSOVER_RATE", 0.7);
        p.optimization.MUTATION_RATE             = parameter_policy::startup<double>(node_, "GA/optimization/MUTATION_RATE", 0.01);
        planner_ = new GA;
        planner_->initParams(p);
    }
    else
    {
        throw std::runtime_error("Unsupported planner_name: " + planner_name_);
    }
    parameter_policy::reject_unused_overrides(node_);
}

/// @brief 释放资源，delete规划器
GlobalPlanning::~GlobalPlanning()
{
    if (planner_)
    {
        delete planner_;
    }
}

/// @brief 设置地图的回调函数，完成栅格地图的设置、地图属性的设置，得到算法内部处理后的地图并发布
void GlobalPlanning::invalidate_path()
{
    active_path_.poses.clear();
    holding_previous_route_ = false;
    publish_replan_speed_limit(false);
    nav_msgs::msg::Path empty;
    empty.header.frame_id = "map";
    empty.header.stamp = task_stamp_;
    pub_path_->publish(empty);
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header = empty.header;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    pub_auxiliary_->publish(markers);
}

void GlobalPlanning::set_map(const nav_msgs::msg::OccupancyGrid & msg,
                             const std::vector<int8_t> * clearance_costs)
{
    map_flag = false;
    const auto & q = msg.info.origin.orientation;
    if (msg.header.frame_id != "map" || msg.info.height == 0 || msg.info.width == 0 ||
        static_cast<std::uint64_t>(msg.info.height) * msg.info.width > 10000000 ||
        msg.data.size() != static_cast<std::uint64_t>(msg.info.height) * msg.info.width ||
        !std::isfinite(msg.info.resolution) || msg.info.resolution <= 0 ||
        !std::isfinite(msg.info.origin.position.x) || !std::isfinite(msg.info.origin.position.y) ||
        !std::isfinite(q.x + q.y + q.z + q.w) || std::abs(q.x) + std::abs(q.y) + std::abs(q.z) > 1e-5 ||
        std::abs(std::abs(q.w) - 1.0) > 1e-5)
    {
        invalidate_path();
        RCLCPP_WARN(node_->get_logger(), "Invalid navigation map; clearing active route");
        return;
    }
    const int rows = msg.info.height;
    const int cols = msg.info.width;
    res_ = msg.info.resolution;
    ori_x_ = msg.info.origin.position.x;
    ori_y_ = msg.info.origin.position.y;
    planner_->setMapInfo(res_, ori_x_, ori_y_);

    cv::Mat map = cv::Mat::zeros(rows, cols, CV_8UC1);
    for (size_t i = 0; i < rows; i++)
    {
        for (size_t j = 0; j < cols; j++)
        {
            const auto value = msg.data[i * cols + j];
            if (enable_continuous_terrain_ &&
                (value < terrain_cost::unknown || value > terrain_cost::lethal))
            {
                invalidate_path();
                RCLCPP_WARN(node_->get_logger(), "Continuous terrain cost is outside [-1, 100]");
                return;
            }
            map.at<uchar>(i, j) = value < 0
                ? (enable_continuous_terrain_ ? terrain_cost::unknown_unsigned : terrain_cost::lethal)
                : value;
        }
    }
    try {
        if (clearance_costs) {
            if (clearance_costs->size() != msg.data.size())
                throw std::runtime_error("Clearance costs must match the baseline grid");
            cv::Mat patch(rows, cols, CV_8UC1, cv::Scalar(255));
            for (std::size_t i = 0; i < clearance_costs->size(); ++i) {
                const int value = (*clearance_costs)[i];
                if (value < -1 || value > 100)
                    throw std::runtime_error("Clearance cost is outside [-1, 100]");
                if (value >= 0 && msg.data[i] >= 0)
                    patch.ptr<uchar>()[i] = value;
            }
            map_flag = static_cast<TSHAstar *>(planner_)->setMap(map, patch);
        } else {
            map_flag = planner_->setMap(map);
        }
    }
    catch (const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "Map rejected: %s", e.what());
    }
    if (!map_flag) { invalidate_path(); return; }

    if (map_flag)
    {
        cv::Mat processed_map;
        planner_->getProcessedMap(processed_map);

        nav_msgs::msg::OccupancyGrid new_msg;
        new_msg.header.frame_id = msg.header.frame_id;
        new_msg.header.stamp = node_->now();
        new_msg.info = msg.info;
        new_msg.data.resize(msg.data.size());
        for (size_t i = 0; i < rows; i++)
        {
            for (size_t j = 0; j < cols; j++)
            {
                const auto value = processed_map.at<uchar>(i, j);
                new_msg.data[i * cols + j] = enable_continuous_terrain_ && value == terrain_cost::unknown_unsigned
                    ? terrain_cost::unknown : value;
            }
        }
        pub_processed_map_->publish(new_msg);
    }
}

/// @brief 订阅到终点时捕捉车辆当前位置并设置为起点；话题终点设置为重点；发布原始路径和平滑后的路径。
void GlobalPlanning::set_goal(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
    // A stamped goal is the task identity propagated through both planning stages.
    if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000) {
        goal_request_.reset();
        obstacle_replan_pending_ = false;
        invalidate_path(); return;
    }
    if ((msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0) &&
        rclcpp::Time(msg->header.stamp) <= rclcpp::Time(task_stamp_)) return;
    task_stamp_ = msg->header.stamp;
    goal_request_ = msg;
    obstacle_replan_pending_ = false;
    last_obstacle_replan_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    last_replan_success_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    goal_flag = false;
    invalidate_path();
    if (enable_global_obstacle_replan_) {
        std::set<std::size_t> cells;
        for (const auto & entry : live_obstacles_) cells.insert(entry.first);
        if (cells != applied_obstacle_cells_) apply_live_obstacle_map(cells);
    }
    plan_to_goal(*msg);
}

bool GlobalPlanning::plan_to_goal(const geometry_msgs::msg::PoseStamped & request)
{
    goal_flag = false;
    if (!map_flag || (task_stamp_.sec == 0 && task_stamp_.nanosec == 0)) {
        RCLCPP_WARN(node_->get_logger(), "Cannot plan: navigation map is unavailable or goal has no timestamp");
        return false;
    }
    geometry_msgs::msg::PoseStamped goal = request;
    if (!std::isfinite(goal.pose.position.x) || !std::isfinite(goal.pose.position.y)) return false;
    geometry_msgs::msg::TransformStamped tfs;
    std::vector<cv::Point2d> path;
    std::vector<std::vector<cv::Point2d>> auxiliary_info;
    try
    {
        if (goal.header.frame_id != "map") {
            if (goal.header.frame_id.empty()) return false;
            tf2::doTransform(request, goal, buffer_.lookupTransform("map", goal.header.frame_id, rclcpp::Time(0)));
        }
        tfs = buffer_.lookupTransform("map", "veh", rclcpp::Time(0));
        const double age = (node_->now() - rclcpp::Time(tfs.header.stamp)).seconds();
        const auto & q = goal.pose.orientation;
        if (age < -0.1 || age > tf_timeout_sec_) {
            RCLCPP_WARN(node_->get_logger(),
                "Cannot plan: map -> veh TF age %.3f s exceeds allowed [-0.1, %.3f] s; resend goal after localization recovers",
                age, tf_timeout_sec_);
            return false;
        }
        if (
            !std::isfinite(q.x + q.y + q.z + q.w) ||
            q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1e-6) return false;
        const double sx = tfs.transform.translation.x, sy = tfs.transform.translation.y;
        const double gx = goal.pose.position.x, gy = goal.pose.position.y;
        const auto * tsh = dynamic_cast<const TSHAstar *>(planner_);
        const bool start_ok = planner_->setStartPoint(sx, sy);
        const bool goal_ok = planner_->setEndPoint(gx, gy);
        if (!start_ok)
            RCLCPP_WARN(node_->get_logger(), "Start rejected at (%.3f, %.3f): %s", sx, sy,
                tsh ? tsh->rejectionReason(sx, sy).c_str() : "check map bounds and occupancy");
        if (!goal_ok)
            RCLCPP_WARN(node_->get_logger(), "Goal rejected at (%.3f, %.3f): %s", gx, gy,
                tsh ? tsh->rejectionReason(gx, gy).c_str() : "check map bounds and occupancy");
        if (!start_ok || !goal_ok) return false;
        goal_flag = planner_name_ != "TSHAstar" ||
            (planner_->setStartPointYaw(tf2::getYaw(tfs.transform.rotation)) &&
             planner_->setEndPointYaw(tf2::getYaw(goal.pose.orientation)));
        if (!goal_flag || !planner_->getPath(path, auxiliary_info) || path.size() < 3) {
            RCLCPP_WARN(node_->get_logger(), "Global planner produced no valid route from (%.3f, %.3f) to (%.3f, %.3f)",
                tfs.transform.translation.x, tfs.transform.translation.y,
                goal.pose.position.x, goal.pose.position.y);
            return false;
        }
        for (const auto & p : path) if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
        if (planner_name_ == "TSHAstar" &&
            (std::hypot(path.front().x - tfs.transform.translation.x,
                        path.front().y - tfs.transform.translation.y) > 1e-3 ||
             std::hypot(path.back().x - goal.pose.position.x,
                        path.back().y - goal.pose.position.y) > 1e-3)) {
            RCLCPP_WARN(node_->get_logger(), "TSHAstar endpoint mismatch; route remains invalid");
            goal_flag = false;
            return false;
        }
    }
    catch (const std::exception & e)
    {
        RCLCPP_WARN(node_->get_logger(), "Planning failed; route remains invalid: %s", e.what());
        return false;
    }
    // Some planners provide fewer optional visualization layers.
    auxiliary_info.resize(std::max<std::size_t>(9, auxiliary_info.size()));
    if (planner_name_ == "RRT" || planner_name_ == "RRTstar")
        auxiliary_info[0].resize(std::min(auxiliary_info[0].size(), auxiliary_info[1].size()));

    // 规划路径信息
    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = "map";
    path_msg.header.stamp = task_stamp_;
    for (cv::Point2d & p : path)
    {
        geometry_msgs::msg::PoseStamped m;
        m.header = path_msg.header;
        m.pose.position.x = p.x;
        m.pose.position.y = p.y;
        m.pose.position.z = tfs.transform.translation.z;
        m.pose.orientation.w = 1.0;
        path_msg.poses.push_back(m);
    }

    if (enable_global_obstacle_replan_ && !applied_obstacle_cells_.empty()) {
        const auto & p = tfs.transform.translation;
        if (route_intersects_obstacles(path_msg, applied_obstacle_cells_, p.x, p.y)) {
            RCLCPP_WARN(node_->get_logger(), "Rejected global route entering confirmed obstacle clearance");
            return false;
        }
    }
    
    // 辅助信息
    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker clean_marker;
    clean_marker.header = path_msg.header;
    clean_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(std::move(clean_marker));
    if (planner_name_ == "TSHAstar")
    {
        // 用于显示
        visualization_msgs::msg::Marker line_marker;
        line_marker.header = path_msg.header;
        line_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line_marker.action = visualization_msgs::msg::Marker::ADD;
        line_marker.pose.orientation.x = 0.0;
        line_marker.pose.orientation.y = 0.0;
        line_marker.pose.orientation.z = 0.0;
        line_marker.pose.orientation.w = 1.0;
        visualization_msgs::msg::Marker points_marker;
        points_marker.header = path_msg.header;
        points_marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
        points_marker.action = visualization_msgs::msg::Marker::ADD;
        points_marker.pose.orientation.x = 0.0;
        points_marker.pose.orientation.y = 0.0;
        points_marker.pose.orientation.z = 0.0;
        points_marker.pose.orientation.w = 1.0;


        // 0. 规划原始节点
        points_marker.ns = "search_raw_nodes";
        points_marker.id = 0;
        points_marker.scale.x = 0.35;
        points_marker.scale.y = 0.35;
        points_marker.scale.z = 0.35;
        points_marker.color.a = 0.9;
        points_marker.color.r = 0.0 / 255.0;
        points_marker.color.g = 0.0 / 255.0;
        points_marker.color.b = 255.0 / 255.0;
        points_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[0].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[0][i].x;
            p.y = auxiliary_info[0][i].y;
            p.z = 1;
            points_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(points_marker);


        // 1. 规划扩展节点
        points_marker.ns = "search_expanded_nodes";
        points_marker.id = 1;
        points_marker.scale.x = 0.2;
        points_marker.scale.y = 0.2;
        points_marker.scale.z = 0.2;
        points_marker.color.a = 1.0;
        points_marker.color.r = 65.0 / 255.0;
        points_marker.color.g = 105.0 / 255.0;
        points_marker.color.b = 255.0 / 255.0;
        points_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[1].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[1][i].x;
            p.y = auxiliary_info[1][i].y;
            p.z = 0;
            points_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(points_marker);


        // 2. 去除冗余点后的关键节点
        points_marker.ns = "search_key_nodes";
        points_marker.id = 2;
        points_marker.scale.x = 0.6;
        points_marker.scale.y = 0.6;
        points_marker.scale.z = 0.6;
        points_marker.color.a = 1.0;
        points_marker.color.r = 255.0 / 255.0;
        points_marker.color.g = 215.0 / 255.0;
        points_marker.color.b = 0.0 / 255.0;
        points_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[2].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[2][i].x;
            p.y = auxiliary_info[2][i].y;
            p.z = 2;
            points_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(points_marker);


        // 3. 进行曲线平滑后的结果
        line_marker.ns = "search_bspline_smooth_path";
        line_marker.id = 3;
        line_marker.scale.x = 0.3;
        line_marker.scale.y = 0.3;
        line_marker.scale.z = 0.3;
        line_marker.color.a = 0.8;
        line_marker.color.r = 255.0 / 255.0;
        line_marker.color.g = 165.0 / 255.0;
        line_marker.color.b = 0.0 / 255.0;
        line_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[3].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[3][i].x;
            p.y = auxiliary_info[3][i].y;
            p.z = 3;
            line_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(line_marker);


        // 4. 平滑后曲线均匀采样点
        points_marker.ns = "search_s_sample_points";
        points_marker.id = 4;
        points_marker.scale.x = 0.3;
        points_marker.scale.y = 0.3;
        points_marker.scale.z = 0.3;
        points_marker.color.a = 1.0;
        points_marker.color.r = 255.0 / 255.0;
        points_marker.color.g = 255.0 / 255.0;
        points_marker.color.b = 0.0 / 255.0;
        points_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[4].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[4][i].x;
            p.y = auxiliary_info[4][i].y;
            p.z = 4;
            points_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(points_marker);


        // 5. 进行数值优化平滑后的结果
        line_marker.ns = "search_optimized_path";
        line_marker.id = 5;
        line_marker.scale.x = 0.3;
        line_marker.scale.y = 0.3;
        line_marker.scale.z = 0.3;
        line_marker.color.a = 0.8;
        line_marker.color.r = 238.0 / 255.0;
        line_marker.color.g = 44.0 / 255.0;
        line_marker.color.b = 44.0 / 255.0;
        line_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[5].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[5][i].x;
            p.y = auxiliary_info[5][i].y;
            p.z = 5;
            line_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(line_marker);


        // 6. dp后的路径和上下边界
        // 6.1 dp路径
        line_marker.ns = "sample_dp_path";
        line_marker.id = 6;
        line_marker.scale.x = 0.3;
        line_marker.scale.y = 0.3;
        line_marker.scale.z = 0.3;
        line_marker.color.a = 0.8;
        line_marker.color.r = 54.0 / 255.0;
        line_marker.color.g = 54.0 / 255.0;
        line_marker.color.b = 54.0 / 255.0;
        line_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[6].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[6][i].x;
            p.y = auxiliary_info[6][i].y;
            p.z = 6;
            line_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(line_marker);
        // 6.2 dp得到的下边界
        line_marker.ns = "sample_dp_lower_bound";
        line_marker.id = 7;
        line_marker.scale.x = 0.4;
        line_marker.scale.y = 0.4;
        line_marker.scale.z = 0.4;
        line_marker.color.a = 0.9;
        line_marker.color.r = 47.0 / 255.0;
        line_marker.color.g = 79.0 / 255.0;
        line_marker.color.b = 79.0 / 255.0;
        line_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[7].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[7][i].x;
            p.y = auxiliary_info[7][i].y;
            p.z = 7;
            line_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(line_marker);
        // 6.3 dp得到的上边界
        line_marker.ns = "sample_dp_upper_bound";
        line_marker.id = 8;
        line_marker.scale.x = 0.4;
        line_marker.scale.y = 0.4;
        line_marker.scale.z = 0.4;
        line_marker.color.a = 0.9;
        line_marker.color.r = 47.0 / 255.0;
        line_marker.color.g = 79.0 / 255.0;
        line_marker.color.b = 79.0 / 255.0;
        line_marker.points.clear();
        for (size_t i = 0; i < auxiliary_info[8].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[8][i].x;
            p.y = auxiliary_info[8][i].y;
            p.z = 7;
            line_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(line_marker);
    }
    else if (planner_name_ == "Astar")
    {
        // 用于显示
        visualization_msgs::msg::Marker points_marker;
        points_marker.header = path_msg.header;
        points_marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
        points_marker.action = visualization_msgs::msg::Marker::ADD;
        points_marker.pose.orientation.x = 0.0;
        points_marker.pose.orientation.y = 0.0;
        points_marker.pose.orientation.z = 0.0;
        points_marker.pose.orientation.w = 1.0;


        // 0. 规划扩展节点
        points_marker.ns = "expanded_nodes";
        points_marker.id = 0;
        points_marker.scale.x = 0.2;
        points_marker.scale.y = 0.2;
        points_marker.scale.z = 0.2;
        points_marker.color.a = 0.7;
        points_marker.color.r = 65.0 / 255.0;
        points_marker.color.g = 105.0 / 255.0;
        points_marker.color.b = 255.0 / 255.0;
        for (size_t i = 0; i < auxiliary_info[0].size(); i++)
        {
            geometry_msgs::msg::Point p;
            p.x = auxiliary_info[0][i].x;
            p.y = auxiliary_info[0][i].y;
            p.z = 0;
            points_marker.points.push_back(std::move(p));
        }
        marker_array.markers.push_back(points_marker);
    }
    else if (planner_name_ == "RRT" || planner_name_ == "RRTstar")
    {
        // 用于显示
        visualization_msgs::msg::Marker lines_marker;
        lines_marker.header = path_msg.header;
        lines_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        lines_marker.action = visualization_msgs::msg::Marker::ADD;
        lines_marker.pose.orientation.x = 0.0;
        lines_marker.pose.orientation.y = 0.0;
        lines_marker.pose.orientation.z = 0.0;
        lines_marker.pose.orientation.w = 1.0;
        visualization_msgs::msg::Marker points_marker;
        points_marker.header = path_msg.header;
        points_marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
        points_marker.action = visualization_msgs::msg::Marker::ADD;
        points_marker.pose.orientation.x = 0.0;
        points_marker.pose.orientation.y = 0.0;
        points_marker.pose.orientation.z = 0.0;
        points_marker.pose.orientation.w = 1.0;


        // 0. rrt树上所有节点
        lines_marker.ns = "tree_lines";
        lines_marker.id = 0;
        lines_marker.scale.x = 0.2;
        lines_marker.scale.y = 0.2;
        lines_marker.scale.z = 0.2;
        lines_marker.color.a = 0.7;
        lines_marker.color.r = 255.0 / 255.0;
        lines_marker.color.g = 215.0 / 255.0;
        lines_marker.color.b = 0.0 / 255.0;

        points_marker.ns = "tree_nodes";
        points_marker.id = 1;
        points_marker.scale.x = 0.4;
        points_marker.scale.y = 0.4;
        points_marker.scale.z = 0.4;
        points_marker.color.a = 1.0;
        points_marker.color.r = 139.0 / 255.0;
        points_marker.color.g = 105.0 / 255.0;
        points_marker.color.b = 20.0 / 255.0;
        for (size_t i = 0; i < auxiliary_info[0].size(); i++)
        {
            geometry_msgs::msg::Point p1;
            p1.x = auxiliary_info[0][i].x;
            p1.y = auxiliary_info[0][i].y;
            p1.z = 0;
            points_marker.points.push_back(p1);
            p1.z = 5;
            lines_marker.points.push_back(std::move(p1));
            geometry_msgs::msg::Point p2;
            p2.x = auxiliary_info[1][i].x;
            p2.y = auxiliary_info[1][i].y;
            p2.z = 0;
            lines_marker.points.push_back(std::move(p2));
        }
        marker_array.markers.push_back(lines_marker);
        marker_array.markers.push_back(points_marker);
    }
    else if (planner_name_ == "GA")
    {
    }

    active_path_ = path_msg;
    pub_path_->publish(path_msg);
    pub_auxiliary_->publish(marker_array);

    if (info_flag_)
    {
        planner_->showAllInfo(save_flag_, save_dir_path_);
    }
    return true;
}
