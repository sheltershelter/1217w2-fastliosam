#include "common/terrain_cost.hpp"
#include "global_planning/planners/TSHAstar.h"


// ========================= TSHAstar::TSHAstarHelper =========================

std::string TSHAstar::TSHAstarHelper::paramsInfo() const
{
    const TSHAstar * TSHAstar_planner = dynamic_cast<const TSHAstar *>(planner_);
    const TSHAstarParams & TSHAstar_params = TSHAstar_planner->params_;

    std::stringstream params_info;
    params_info << "[Params Info]:\n";
    PRINT_STRUCT(params_info, TSHAstar_params);
    return params_info.str();
}

std::string TSHAstar::TSHAstarHelper::mapInfo() const
{
    const TSHAstar * TSHAstar_planner = dynamic_cast<const TSHAstar *>(planner_);

    std::stringstream map_info;
    map_info << "[Map Info]:\n"
             << "  rows: "        << TSHAstar_planner->rows_ << std::endl
             << "  cols: "        << TSHAstar_planner->cols_ << std::endl
             << "  resolution: "  << TSHAstar_planner->res_ << std::endl
             << "  start point: " << TSHAstar_planner->start_point_ << std::endl
             << "  end point:   " << TSHAstar_planner->end_point_ << std::endl;
    return map_info.str();
}

std::string TSHAstar::TSHAstarHelper::resultInfo() const
{
    std::stringstream result_info;
    result_info << "[Result Info]:\n";
    PRINT_STRUCT(result_info, search);
    PRINT_STRUCT(result_info, sample);
    return result_info.str();
}
// ========================= TSHAstar::TSHAstarHelper =========================


// ========================= TSHAstar::SearchNode =========================

const int TSHAstar::SearchNode::neighbor_offset_table[8][2] =
    {
        {-1,  0},
        { 1,  0},
        { 0, -1},    
        { 0,  1},
        {-1, -1},
        {-1,  1},
        { 1, -1},
        { 1,  1}
    };

const TSHAstar::SearchNode::Direction TSHAstar::SearchNode::direction_table[8] =
    {
        Direction::N,
        Direction::S,
        Direction::W,
        Direction::E,
        Direction::NW,
        Direction::NE,
        Direction::SW,
        Direction::SE
    };
// ========================= TSHAstar::SearchNode =========================


// ========================= TSHAstar =========================

REGISTER_ENUM_BODY(NeighborType,
                   REGISTER_MEMBER(NeighborType::FourConnected),
                   REGISTER_MEMBER(NeighborType::FiveConnected),
                   REGISTER_MEMBER(NeighborType::EightConnected));

REGISTER_ENUM_BODY(HeuristicsType,
                   REGISTER_MEMBER(HeuristicsType::None),
                   REGISTER_MEMBER(HeuristicsType::Manhattan),
                   REGISTER_MEMBER(HeuristicsType::Euclidean),
                   REGISTER_MEMBER(HeuristicsType::Chebyshev),
                   REGISTER_MEMBER(HeuristicsType::Octile));

REGISTER_ENUM_BODY(PathSimplificationType,
                   REGISTER_MEMBER(PathSimplificationType::DouglasPeucker),
                   REGISTER_MEMBER(PathSimplificationType::DistanceThreshold),
                   REGISTER_MEMBER(PathSimplificationType::AngleThreshold),
                   REGISTER_MEMBER(PathSimplificationType::DPPlus));

REGISTER_ENUM_BODY(PathSmoothType,
                   REGISTER_MEMBER(PathSmoothType::Bezier),
                   REGISTER_MEMBER(PathSmoothType::BSpline));

void TSHAstar::initParams(const GlobalPlannerParams & params)
{
    const TSHAstarParams & p = dynamic_cast<const TSHAstarParams &>(params);
    if (p.map.soft_curvature && (!p.map.continuous_terrain ||
        !(p.map.recovery_max_curvature > p.sample.path_qp.VEHICLE_KAPPA_MAX &&
          p.map.recovery_max_curvature <= 3.0 && p.sample.path_qp.WEIGHT_DDL > 0)))
        throw std::invalid_argument("Soft curvature requires continuous terrain, positive DDL weight and nominal < recovery <= 3");
    params_ = p;
    if (params_.map.continuous_terrain)
    {
        params_.map.COST_THRESHOLD = 0;
        params_.map.OBSTACLE_THRESHOLD = terrain_cost::hard_min;
        params_.search.path_simplification.OBSTACLE_THRESHOLD = terrain_cost::hard_min;
    }
}

bool TSHAstar::setMap(const cv::Mat & map)
{
    return setMap(map, {});
}

bool TSHAstar::setMap(const cv::Mat & map, const cv::Mat & clearance_costs)
{
    init_map_ = init_start_point_ = init_end_point_ = false;
    start_node_ = end_node_ = nullptr;
    // 保证地图合理
    rows_ = map.rows;
    if (rows_ == 0)
    {
        std::cout << "地图的行数/高度不能为0！\n";
        init_map_ = false;
        return false;
    }
    
    cols_ = map.cols;
    if (cols_ == 0)
    {
        std::cout << "地图的列数/宽度不能为0！\n";
        init_map_ = false;
        return false;
    }

    channels_ = map.channels();
    if (channels_ != 1)
    {
        std::cout << "地图的通道数/层数必须为1！\n";
        init_map_ = false;
        return false;
    }

    cv::Mat out = map.clone();
    if (!params_.map.continuous_terrain)
    {
        // 计算膨胀核
        const int n = std::max<int>(params_.map.KERNEL_SIZE / 2 * 2 + 1, 3);
        cv::Mat kernel = cv::Mat::zeros(n, n, CV_32FC1);
        const int center = n / 2;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                if (i == center && j == center)
                {
                    kernel.at<float>(i, j) = 1.0;
                }
                else
                {
                    kernel.at<float>(i, j) = 1.0 / (std::hypot(static_cast<float>(i - center), static_cast<float>(j - center)));
                }
            }
        }

        // 地图预处理膨胀
        const cv::Mat & src = map;
        const int kernel_half_width = kernel.cols / 2;
        for (int i = 0; i < rows_; i++)
        {
            for (int j = 0; j < cols_; j++)
            {
                const uchar & cost = src.at<uchar>(i, j);
                if (cost >= params_.map.EXPANDED_MIN_THRESHOLD &&
                    cost <= params_.map.EXPANDED_MAX_THRESHOLD) // 只对正常范围[0, 100]中的值进行膨胀扩展；(100, 255)未定义区域和255为探索区域不进行扩展。可手动修改
                {
                    for (int m = -kernel_half_width; m <= kernel_half_width; m++)
                    {
                        if (i + m < 0)
                        {
                            continue;
                        }
                        if (i + m >= rows_)
                        {
                            break;
                        }

                        for (int n = -kernel_half_width; n <= kernel_half_width; n++)
                        {
                            if (j + n < 0)
                            {
                                continue;
                            }
                            if (j + n >= cols_)
                            {
                                break;
                            }

                            uchar new_cost = static_cast<uchar>(kernel.at<float>(m + kernel_half_width, n + kernel_half_width)
                                                                * cost * params_.map.EXPANDED_K);
                            new_cost = std::min<uchar>(new_cost, 100);  // 防止超过100范围
                            if (out.at<uchar>(i + m, j + n) < new_cost)
                            {
                                out.at<uchar>(i + m, j + n) = new_cost;
                            }
                        }
                    }
                }
            }
        }
    }

    if (!clearance_costs.empty())
    {
        // Replace costs after expansion, leaving the normal expansion outside the passage.
        clearance_costs.copyTo(out, clearance_costs <= 100);
    }

    // 设置地图
    // 0. 设置搜索时所用的特例地图，并过滤掉小代价值栅格
    search_map_.clear();
    search_map_.resize(rows_);
    for (int i = 0; i < rows_; i++)
    {
        std::vector<SearchNode> row(cols_);
        for (int j = 0; j < cols_; j++)
        {
            SearchNode node;
            node.point.x = j;
            node.point.y = i;
            if (out.at<uchar>(i, j) >= params_.map.COST_THRESHOLD)    // 过滤小代价值栅格
            {
                node.cost = out.at<uchar>(i, j);
            }
            else
            {
                node.cost = 0;
                out.at<uchar>(i, j) = 0;
            }

            row[j] = std::move(node);
        }
        search_map_[i] = std::move(row);
    }
    // 1. 离散代价值的障碍物地图，正常范围在[0, 100]，也包括255未探明的情况
    discrete_map_ = std::move(out);
    // 2. 代价值二值化后的障碍物地图，未探明情况视为障碍物。即[0, OBSTACLE_THRESHOLD)值为255，白色，前景；[OBSTACLE_THRESHOLD, 255]值为0，黑色，背景。
    cv::threshold(discrete_map_, binary_map_, params_.map.OBSTACLE_THRESHOLD - 1, 255, cv::ThresholdTypes::THRESH_BINARY_INV);
    // 3. 在二值化地图中进行distanceTransform变换的结果，用于描述每个栅格到障碍物的距离
    cv::distanceTransform(binary_map_, distance_map_, cv::DIST_L2, cv::DIST_MASK_PRECISE, CV_32FC1);
    // 4. 设置采样时所用的地图
    sample_map_.SetMap(distance_map_);

    // Search and simplification must honor the same clearance as Frenet DP.
    // Otherwise a point-sized A* route may enter a corridor that the later
    // constrained QP cannot follow even though a wider detour exists.
    const double clearance=params_.sample.path_dp.COLLISION_DISTANCE/res_;
    for(int row=0;row<rows_;++row)
        for(int col=0;col<cols_;++col)
            if(distance_map_.at<float>(row,col)<clearance)
                search_map_[row][col].cost=params_.map.OBSTACLE_THRESHOLD;


    // printf("地图设置成功，大小 %d x %d\n", rows_, cols_);
    init_map_ = true;
    return true;
}

std::string TSHAstar::rejectionReason(double x, double y) const
{
    if (!init_map_info_ || !init_map_) return "map_unavailable";
    const double gx = (x - ori_x_) / res_, gy = (y - ori_y_) / res_;
    if (!(gx >= 0 && gx < cols_ && gy >= 0 && gy < rows_)) return "outside_map";
    const cv::Point cell(static_cast<int>(gx), static_cast<int>(gy));
    if (search_map_[cell.y][cell.x].cost < params_.map.OBSTACLE_THRESHOLD) return {};
    const double cells = distance_map_.at<float>(cell);
    const int radius = static_cast<int>(std::ceil(std::min<double>(cells, std::max(rows_, cols_))));
    bool unknown = false, hard = false;
    // Inspect only the nearest ring on rejection, including ties.
    for (int row = std::max(0, cell.y-radius); row <= std::min(rows_-1, cell.y+radius); ++row) {
        for (int col = std::max(0, cell.x-radius); col <= std::min(cols_-1, cell.x+radius); ++col) {
            if (std::hypot(col-cell.x, row-cell.y) > cells + 1e-5) continue;
            const int cost = discrete_map_.at<uchar>(row,col);
            if (cost == terrain_cost::unknown_unsigned) unknown = true;
            else if (cost >= params_.map.OBSTACLE_THRESHOLD) hard = true;
        }
    }
    std::ostringstream out;
    out << "cell=" << cell << " cost=" << int(discrete_map_.at<uchar>(cell))
        << " nearest=" << (unknown ? (hard ? "unknown+hard" : "unknown") : "hard")
        << " distance_m=" << cells * res_ << " required_m=" << params_.sample.path_dp.COLLISION_DISTANCE;
    return out.str();
}

bool TSHAstar::setStartPoint(const double x, const double y)
{
    if (!rejectionReason(x, y).empty()) {
        init_start_point_ = false;
        start_node_ = nullptr;
        return false;
    }
    start_point_ = cv::Point2d((x - ori_x_) / res_, (y - ori_y_) / res_);
    start_node_ = &search_map_[static_cast<int>(start_point_.y)][static_cast<int>(start_point_.x)];
    init_start_point_ = true;
    return true;
}

bool TSHAstar::setStartPoint(const cv::Point2d & p)
{
    return setStartPoint(p.x, p.y);
}

bool TSHAstar::setStartPointYaw(const double yaw)
{
    if (!init_start_point_)
    {
        std::cout << "设置起点朝向前必须先设置起点！\n";
        return false;
    }

    start_yaw_ = Math::NormalizeAngle(yaw);

    // 确定起点的朝向
    if (start_yaw_ > -M_PI / 8 && start_yaw_ <= M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::E;
    }
    else if (start_yaw_ > M_PI / 8 && start_yaw_ <= 3 * M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::SE;
    }
    else if (start_yaw_ > 3 * M_PI / 8 && start_yaw_ <= 5 * M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::S;
    }
    else if (start_yaw_ > 5 * M_PI / 8 && start_yaw_ <= 7 * M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::SW;
    }
    else if (start_yaw_ > 7 * M_PI / 8 || start_yaw_ <= -7 * M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::W;
    }
    else if (start_yaw_ > -7 * M_PI / 8 && start_yaw_ <= -5 * M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::NW;
    }
    else if (start_yaw_ > -5 * M_PI / 8 && start_yaw_ <= -3 * M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::N;
    }
    else if (start_yaw_ > -3 * M_PI / 8 && start_yaw_ <= -M_PI / 8)
    {
        start_node_->direction_to_parent = SearchNode::Direction::NE;
    }
    else
    {
        std::cout << "设置起点朝向失败！\n";
        return false;
    }
    return true;
}

bool TSHAstar::setEndPoint(const double x, const double y)
{
    if (!rejectionReason(x, y).empty()) {
        init_end_point_ = false;
        end_node_ = nullptr;
        return false;
    }
    end_point_ = cv::Point2d((x - ori_x_) / res_, (y - ori_y_) / res_);
    end_node_ = &search_map_[static_cast<int>(end_point_.y)][static_cast<int>(end_point_.x)];
    init_end_point_ = true;
    return true;
}

bool TSHAstar::setEndPoint(const cv::Point2d & p)
{
    return setEndPoint(p.x, p.y);
}

bool TSHAstar::setEndPointYaw(const double yaw)
{
    if (!init_end_point_)
    {
        std::cout << "设置终点朝向前必须先设置终点！\n";
        return false;
    }
    end_yaw_ = Math::NormalizeAngle(yaw);
    return true;
}

bool TSHAstar::getProcessedMap(cv::Mat & map) const
{
    if (!init_map_)
    {
        std::cout << "当前无有效地图！\n";
        return false;
    }
    
    map = discrete_map_.clone();
    return true;
}

bool TSHAstar::validCurvature(const std::vector<cv::Point2d> & points, double limit)
{
    if (points.size() < 3 || !std::isfinite(limit) || limit < 0) return false;
    for (size_t i = 2; i < points.size(); ++i) {
        const auto a = points[i-1] - points[i-2];
        const auto b = points[i] - points[i-1];
        const double denominator = cv::norm(a) * cv::norm(b) * cv::norm(a + b);
        if (!(a.dot(b) > 0) || !std::isfinite(denominator) || !(denominator > 1e-10) ||
            2 * std::abs(a.cross(b)) > limit * denominator)
            return false;
    }
    return true;
}

bool TSHAstar::getPath(std::vector<cv::Point2d> & path, std::vector<std::vector<cv::Point2d>> & auxiliary_info)
{
    path.clear();
    auxiliary_info.clear();
    if (!(init_map_ && init_start_point_ && init_end_point_ && init_map_info_))
    {
        std::cout << "请先设置地图、起点和终点！\n";
        return false;
    }

    const bool retry_corridors = params_.map.continuous_terrain && params_.map.retry_corridors;
    const bool enabled = retry_corridors || params_.map.soft_curvature;
    // Original search first. Alternatives add a proximity penalty and bias DP
    // away from cell boundaries by half a diagonal or just over half a cell.
    std::vector<Corridor> candidates{{0, 0}};
    if (retry_corridors)
        candidates.insert(candidates.end(), {{4, std::sqrt(0.5)}, {4, 0.55}, {1, 0.55}});
    // Prefer any valid strict corridor over a tight bend. All additional
    // attempts share the original retry deadline, including the soft QPs.
    if (params_.map.soft_curvature) {
        const auto count = candidates.size();
        for (size_t i = 0; i < count; ++i)
            candidates.push_back({candidates[i].clearance_weight, candidates[i].buffer_cells, true});
    }
    std::vector<cv::Point2d> reserve_path;
    std::vector<std::vector<cv::Point2d>> reserve_aux;
    const auto initial_direction = start_node_->direction_to_parent;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    for (const auto & candidate : candidates) {
        // A strict linearized QP can produce geometry above the preference
        // but still inside the recovery cap. Keep it after clearance checks.
        if (candidate.soft && !reserve_path.empty()) break;
        const bool retry = candidate.soft || candidate.clearance_weight > 0;
        if (retry && std::chrono::steady_clock::now() >= deadline) break;
        // nodesToPath resets the search grid, including its initial heading.
        start_node_->direction_to_parent = initial_direction;
        bool retryable = false;
        if (planCorridor(candidate, deadline, path, auxiliary_info, retryable)) {
            if (retry && std::chrono::steady_clock::now() >= deadline) {
                path.clear();
                auxiliary_info.clear();
                break;
            }
            // The QP bound on l'' + kappa_ref is only a linear approximation.
            const double cap = candidate.soft ? params_.map.recovery_max_curvature :
                params_.sample.path_qp.VEHICLE_KAPPA_MAX;
            if (!enabled || validCurvature(path, cap)) {
                if (candidate.soft) std::cout << "Soft curvature recovered, cap=" << cap << "\n";
                if (retry) std::cout << "Corridor recovered weight=" << candidate.clearance_weight
                    << " buffer_cells=" << candidate.buffer_cells << "\n";
                return true;
            }
            // Without soft QPs only the original strict solution can be
            // retained. Never relax an alternative or exceed the W2 trial cap.
            const double reserve_cap = params_.map.soft_curvature ?
                params_.map.recovery_max_curvature : std::min(1.2, params_.map.recovery_max_curvature);
            if ((params_.map.soft_curvature || (retry_corridors && !retry)) &&
                reserve_path.empty() && validCurvature(path, reserve_cap)) {
                reserve_path.swap(path);
                reserve_aux.swap(auxiliary_info);
            } else {
                std::cout << "Rejected polyline curvature\n";
            }
            retryable = true;
        }
        path.clear();
        auxiliary_info.clear();
        if (!retryable) break;
    }
    if (!reserve_path.empty()) {
        std::cout << "Using clearance-checked path within recovery curvature cap\n";
        path.swap(reserve_path);
        auxiliary_info.swap(reserve_aux);
        return true;
    }
    return false;
}

bool TSHAstar::planCorridor(const Corridor & corridor, std::chrono::steady_clock::time_point deadline,
                      std::vector<cv::Point2d> & path,
                           std::vector<std::vector<cv::Point2d>> & auxiliary_info, bool & retryable)
{
    // 0.初始化helper
    helper_.resetResultInfo();

    // 第一大步：搜索过程建立原始参考路径，并进行初步平滑
    // 1.搜索方法规划原始路径
    std::vector<SearchNode *> raw_nodes;
    retryable = corridor.clearance_weight > 0;
    if (!generateRawNodes(raw_nodes, corridor.clearance_weight))
    {
        std::cout << "搜索规划失败！目标点不可达！\n";
        resetSearchMap();
        return false;
    }

    // 2.节点转成路径点，复原搜索用的地图
    std::vector<cv::Point2i> raw_path;
    nodesToPath(raw_nodes, raw_path);

    // 3.去除冗余节点
    std::vector<cv::Point2i> reduced_path;
    removeRedundantPoints(raw_path, reduced_path);

    // 4.完成路径平滑
    std::vector<cv::Point2d> smooth_path;
    // Smoothing and DP failures are specific to the selected corridor.
    retryable = true;
    if (!smoothPath(reduced_path, smooth_path) || smooth_path.size() < 7) return false;
    // Search uses cell centers, while the task uses continuous map coordinates.
    // Anchor before reference optimization; never append a goal jump afterward.
    smooth_path.front() = start_point_;
    smooth_path.back() = end_point_;

    // 5.转换成ReferencePath格式，并进行优化平滑
    Path::ReferencePath::Ptr reference_path;
    if (!optimizeDiscretePointsPath(smooth_path, reference_path))
    {
        std::cout << "参考路径优化平滑失败！\n";
        return false;
    }

    // 第二大步：使用采样开辟解空间，利用Frenet坐标系优化路径
    // 6.使用dp动态规划开辟凸空间，找到粗解，确定可行域范围
    std::vector<std::pair<double, double>> bounds;
    std::vector<double> sample_s;
    if (!findPathTunnel(reference_path, bounds, sample_s, corridor.buffer_cells))
    {
        std::cout << "路径DP失败！\n";
        return false;
    }

    // 7. 使用分段加加速度进行平滑，得到最终路径
    const double remaining = (corridor.soft || corridor.clearance_weight > 0) ?
        std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count() : 3.0;
    if (remaining <= 0.0) return false;
    if (!optimizePiecewiseJerkPath(reference_path, bounds, sample_s, path, retryable, remaining, corridor.soft))
    {
        std::cout << "路径QP失败！\n";
        return false;
    }

    // 辅助信息赋值
    // 8.auxiliary_info赋值
    auxiliary_info.clear();
    auxiliary_info.push_back(std::move(helper_.search.path_search.raw_path));
    auxiliary_info.push_back(std::move(helper_.search.path_search.nodes));
    auxiliary_info.push_back(std::move(helper_.search.path_simplification.reduced_path));
    auxiliary_info.push_back(std::move(helper_.search.path_smooth.smooth_path));
    auxiliary_info.push_back(std::move(helper_.search.path_optimization.sample_path));
    auxiliary_info.push_back(std::move(helper_.search.path_optimization.optimized_path));
    auxiliary_info.push_back(std::move(helper_.sample.path_dp.dp_path));
    auxiliary_info.push_back(std::move(helper_.sample.path_dp.lower_bound));
    auxiliary_info.push_back(std::move(helper_.sample.path_dp.upper_bound));

    return true;
}


std::vector<size_t> TSHAstar::getNeighborsIndex(const SearchNode * const node) const
{
    std::vector<size_t> index_range;
    switch (params_.search.path_search.NEIGHBOR_TYPE)
    {
    case NeighborType::FourConnected:
        index_range = { 0, 1, 2, 3 };
        break;
    case NeighborType::FiveConnected:
        switch (node->direction_to_parent)
        {
        case SearchNode::Direction::N:
            index_range = { 0, 2, 3, 4, 5 };
            break;
        case SearchNode::Direction::S:
            index_range = { 1, 2, 3, 6, 7 };
            break;
        case SearchNode::Direction::W:
            index_range = { 0, 1, 2, 4, 6 };
            break;
        case SearchNode::Direction::E:
            index_range = { 0, 1, 3, 5, 7 };
            break;
        case SearchNode::Direction::NW:
            index_range = { 0, 2, 4, 5, 6 };
            break;
        case SearchNode::Direction::NE:
            index_range = { 0, 3, 4, 5, 7 };
            break;
        case SearchNode::Direction::SW:
            index_range = { 1, 2, 4, 6, 7 };
            break;
        case SearchNode::Direction::SE:
            index_range = { 1, 3, 5, 6, 7 };
            break;
        default:    // UNKNOWN情形下，返回全部邻居
            index_range = { 0, 1, 2, 3, 4, 5, 6, 7 };
            break;
        }
        break;
    case NeighborType::EightConnected:
        index_range = { 0, 1, 2, 3, 4, 5, 6, 7 };
        break;
    default:
        break;
    }
    return index_range;
}

double TSHAstar::getG(const SearchNode * const n,
                      const SearchNode::Direction direction,
                      const SearchNode::Direction par_direction) const
{
    uint8_t dir = static_cast<uint8_t>(direction);
    uint8_t par_dir = static_cast<uint8_t>(par_direction);

    const double dis_cost = (dir & 0x10) == 0x00 ? 1 : 1.4142135623730950;                          // 扩展该节点的距离代价
    const double trav_cost = std::exp(n->cost * 0.01 * params_.search.path_search.TRAV_COST_K);   // 可通行度代价系数
    double turn_cost = 1;
    // 不可能出现反向直行的情况，因为parent的parent一定已经加入了CLOSE集合，在搜索parent的扩展节点时一定不会有parent的parent
    if (dir == par_dir)                         // 同向直行
    {
        turn_cost = params_.search.path_search.TURN_COST_STRAIGHT;
    }
    else if ((dir & par_dir) == dir ||
             (dir & par_dir) == par_dir)        // 同向斜行
    {
        turn_cost = params_.search.path_search.TURN_COST_SLANT;
    }
    else if (((dir ^ par_dir) & 0x10) == 0x00)  // 垂向直行
    {
        turn_cost = params_.search.path_search.TURN_COST_VERTICAL;
    }
    else                                        // 反向斜行
    {
        turn_cost = params_.search.path_search.TURN_COST_REVERSE_SLANT;
    }
    return trav_cost * turn_cost * dis_cost;
}

void TSHAstar::getH(SearchNode * const n) const
{
    cv::Point2i & p = n->point;
    double h = 0;
    double dx = 0.0;
    double dy = 0.0;
    switch (params_.search.path_search.HEURISTICS_TYPE)
    {
    case HeuristicsType::None:
        break;
    case HeuristicsType::Manhattan:
        h = std::fabs(p.x - end_node_->point.x) + std::fabs(p.y - end_node_->point.y);
        break;
    case HeuristicsType::Euclidean:
        h = std::sqrt(std::pow(p.x - end_node_->point.x, 2) + std::pow(p.y - end_node_->point.y, 2));
        break;
    case HeuristicsType::Chebyshev:
        h = std::max(std::abs(p.x - end_node_->point.x), std::abs(p.y - end_node_->point.y));
        break;
    case HeuristicsType::Octile:
        static constexpr double k = 0.4142135623730950; // std::sqrt(2) - 1
        dx = std::fabs(p.x - end_node_->point.x);
        dy = std::fabs(p.y - end_node_->point.y);
        h = std::max(dx, dy) + k * std::min(dx, dy);
        break;
    default:
        break;
    }
    n->h = h;
}

void TSHAstar::getW(SearchNode * const n) const
{
    // n->w = 1;
    // return;

    if (n->w >= 0) // 有数据说明已经存在针对当前地图的计算结果，直接返回
    {
        return;
    }

    // 计算周围节点的平均代价
    const int kernel_size = 11;
    int num = 0;
    double sum = 0.0;
    for (int k = -kernel_size / 2; k <= kernel_size / 2; k++)
    {
        for (int l = -kernel_size / 2; l <= kernel_size / 2; l++)   
        {
            if ((n->point.y + k >= 0 && n->point.y + k < rows_) &&
                (n->point.x + l >= 0 && n->point.x + l < cols_)) // 保证当前索引不溢出
            {
                num++;
                sum += search_map_[n->point.y + k][n->point.x + l].cost;
            }
        }
    }
    // 障碍物密度 P ∈ (0, 1)
    const double P = sum / num / 100.0;
    // 权重 w ∈ (1, ∞)
    n->w = 1 - 1 * std::log(P);
}

void TSHAstar::resetSearchMap()
{
    for (int i = 0; i < rows_; i++)
    {
        for (int j = 0; j < cols_; j++)
        {
            search_map_[i][j].g = 0;
            search_map_[i][j].h = 0;
            search_map_[i][j].w = 1;
            search_map_[i][j].f = 0;
            search_map_[i][j].type = SearchNode::NodeType::UNKNOWN;
            search_map_[i][j].parent_node = nullptr;
            search_map_[i][j].direction_to_parent = SearchNode::Direction::UNKNOWN;
        }
    }
}

bool TSHAstar::generateRawNodes(std::vector<SearchNode *> & raw_nodes, double clearance_weight)
{
    // 初始节点
    auto start_time = std::chrono::steady_clock::now();
    start_node_->g = 0;
    getH(start_node_);
    // getW(start_node_);
    // start_node_->f = start_node_->g + start_node_->w * start_node_->h;
    start_node_->f = start_node_->g + start_node_->h;
    start_node_->parent_node = nullptr;
    std::priority_queue<SearchNode *, std::vector<SearchNode*>, SearchNode::NodePointerCmp> queue;
    queue.push(start_node_);


    // 循环遍历
    while (queue.empty() == false)  // 队列为空，一般意味着无法到达终点
    {
        SearchNode * const this_node = queue.top();
        const cv::Point2i & this_point = this_node->point;
        queue.pop();

        this_node->type = SearchNode::NodeType::CLOSED;
        if (this_node == end_node_)  // 已经到达终点
            break;
        
        // 根据参数，确定搜素领域的范围
        std::vector<size_t> index_range = getNeighborsIndex(this_node);
        for (size_t & index : index_range)
        {
            const int & k = SearchNode::neighbor_offset_table[index][0];
            const int & l = SearchNode::neighbor_offset_table[index][1];
            if (((this_point.y + k >= 0 && this_point.y + k < rows_) &&
                 (this_point.x + l >= 0 && this_point.x + l < cols_)) == false) // 保证当前索引不溢出
            {
                continue;
            }
            
            SearchNode * const new_node = &search_map_[this_point.y + k][this_point.x + l];
            const cv::Point2i & new_point = new_node->point;
            if ((new_node->cost < params_.map.OBSTACLE_THRESHOLD &&         // 保证该节点是非障碍物节点，才能联通。代价地图[0, 100] 0可通过 100不可通过 
                 new_node->type != SearchNode::NodeType::CLOSED) == false)  // 不对已加入CLOSED的数据再次判断
            {
                continue;
            }

            const SearchNode::Direction direction = SearchNode::direction_table[index];
            double gi = getG(new_node, direction, this_node->direction_to_parent);
            // Penalize travel near the clearance boundary without editing the costmap.
            if (clearance_weight > 0) {
                const double distance = distance_map_.at<float>(new_point) * res_;
                const double ratio = params_.sample.path_dp.COLLISION_DISTANCE / std::max(distance, 1e-3);
                gi *= 1.0 + clearance_weight * ratio * ratio;
            }
            if (new_node->type == SearchNode::NodeType::UNKNOWN)
            {
                new_node->g = this_node->g + gi;
                getH(new_node);
                // getW(new_node);
                // new_node->f = new_node->g + new_node->w * new_node->h;
                new_node->f = new_node->g + new_node->h;
                new_node->type = SearchNode::NodeType::OPENED;
                new_node->parent_node = this_node;
                new_node->direction_to_parent = direction;
                queue.push(std::move(new_node));

                // 按顺序记录访问到的节点
                helper_.search.path_search.nodes.emplace_back((new_point.x + 0.5) * res_ + ori_x_,
                                                              (new_point.y + 0.5) * res_ + ori_y_);

            }
            else //new_node->type == NodeType::OPENED
            {
                if (new_node->g > this_node->g + gi)        // 更新最近距离
                {
                    new_node->g = this_node->g + gi;
                    // new_node->f = new_node->g + new_node->w * new_node->h;
                    new_node->f = new_node->g + new_node->h;
                    new_node->parent_node = this_node;
                    new_node->direction_to_parent = direction;
                }
            }

            helper_.search.path_search.raw_node_counter++;       // 访问节点的总次数
        }
    }


    // 保存结果路径
    raw_nodes.clear();
    SearchNode * path_node = end_node_;
    while (path_node != nullptr)
    {
        raw_nodes.push_back(path_node);
        helper_.search.path_search.raw_path.emplace_back((path_node->point.x + 0.5) * res_ + ori_x_,
                                                         (path_node->point.y + 0.5) * res_ + ori_y_);

        path_node = path_node->parent_node;
    }
    std::reverse(raw_nodes.begin(), raw_nodes.end());                                                       // 翻转使得路径点从起点到终点排列
    std::reverse(helper_.search.path_search.raw_path.begin(), helper_.search.path_search.raw_path.end());   // 翻转使得路径点从起点到终点排列

    // 保存结果信息
    auto end_time = std::chrono::steady_clock::now();
    helper_.search.path_search.raw_node_nums = helper_.search.path_search.nodes.size();     // 访问到的节点数
    helper_.search.path_search.raw_path_size = helper_.search.path_search.raw_path.size();  // 路径长度
    helper_.search.path_search.cost_time = (end_time - start_time).count() / 1000000.0;     // 算法耗时 ms
    return raw_nodes.size() > 1;
}

void TSHAstar::nodesToPath(const std::vector<SearchNode *> & nodes, std::vector<cv::Point2i> & path)
{
    path.clear();
    for (const SearchNode * const n : nodes)
    {
        path.push_back(n->point);
    }

    resetSearchMap();
}

void TSHAstar::removeRedundantPoints(const std::vector<cv::Point2i> & raw_path, std::vector<cv::Point2i> & reduced_path)
{
    reduced_path.clear();
    if (raw_path.size() <= 2)  // 只有两个点，说明只是起点和终点
    {
        reduced_path.insert(reduced_path.end(), raw_path.begin(), raw_path.end());
        helper_.search.path_simplification.reduced_path_size = reduced_path.size();
        helper_.search.path_simplification.cost_time = 0;
        return;
    }

    auto start_time = std::chrono::steady_clock::now();
    switch (params_.search.path_simplification.PATH_SIMPLIFICATION_TYPE)
    {
    // 1.使用Douglas-Peucker法去除冗余点
    // 测试结果：× 1. 也会破坏对称结构。
    //         √ 2. 但保留的点都很具有特征点代表性
    //         √ 3. 感觉在徐工地图上超级棒，甚至感觉不用平滑，用原始的折线也不错。
    case PathSimplificationType::DouglasPeucker:
        Path::Simplification::DouglasPeucker(raw_path, reduced_path, params_.search.path_simplification.DISTANCE_THRESHOLD / res_);
        break;

    // 2.使用垂距限值法去除冗余点
    // 测试结果：√ 1. 能够较为有效的保留对称的形状；
    //         × 2. 但是只去除一轮的话，（由于节点特别密集）会存在连续的2 / 3个点都存在，还需要二次去除
    case PathSimplificationType::DistanceThreshold:
        Path::Simplification::DistanceThreshold(raw_path, reduced_path, params_.search.path_simplification.DISTANCE_THRESHOLD / res_);
        break;

    // 3.使用角度限值法去除冗余点
    // 测试结果：× 1. 感觉容易破坏对称结构。本来对称的节点去除冗余点后有较为明显的差异，导致效果变差。
    //         √ 2. 在长直线路径下，能够有效去除多余歪点，只剩起点终点。
    case PathSimplificationType::AngleThreshold:
        Path::Simplification::AngleThreshold(raw_path, reduced_path, params_.search.path_simplification.ANGLE_THRESHOLD);
        break;

    // 4.使用改进的Douglas-Peucker法去除冗余点
    // 测试结果：在DP的基础上，增加了对障碍物的处理。
    case PathSimplificationType::DPPlus:
    {
        cv::Mat clearance_mask;
        const int comparison = params_.map.continuous_terrain ? cv::CMP_LT : cv::CMP_GE;
        cv::compare(distance_map_,params_.sample.path_dp.COLLISION_DISTANCE/res_,clearance_mask,comparison);
        Path::Simplification::DPPlus(clearance_mask, raw_path, reduced_path, params_.search.path_simplification.OBSTACLE_THRESHOLD,
                                                                          params_.search.path_simplification.DISTANCE_THRESHOLD / res_, 
                                                         static_cast<int>(params_.search.path_simplification.LINE_WIDTH / res_ + 0.5),
                                                                          params_.search.path_simplification.MAX_INTAVAL / res_);
        break;
    }
        
    default:
        reduced_path = raw_path;
        break;
    }
    auto end_time = std::chrono::steady_clock::now();

    helper_.search.path_simplification.reduced_path_size = reduced_path.size();
    helper_.search.path_simplification.cost_time = (end_time - start_time).count() / 1000000.0;
    std::for_each(reduced_path.begin(), reduced_path.end(), [this](cv::Point2i & p)
        {
            this->helper_.search.path_simplification.reduced_path.emplace_back((p.x + 0.5) * res_ + ori_x_,
                                                                               (p.y + 0.5) * res_ + ori_y_);
        });
}

bool TSHAstar::smoothPath(const std::vector<cv::Point2i> & raw_path, std::vector<cv::Point2d> & smooth_path)
{
    smooth_path.clear();
    if (raw_path.size() == 0)
    {
        return false;
    }

    auto start_time = std::chrono::steady_clock::now();
    switch (params_.search.path_smooth.PATH_SMOOTH_TYPE)
    {
    // 使用优化后的分段三阶贝塞尔曲线进行平滑
    // 测试结果：不好。
    //         1. 手动拼接处曲率变化较为明显。
    //         2. 曲线会更倾向于中间，而非控制点。在两个控制点间隔较远时会更加明显，效果更差。
    //         3. 速度比B样条慢。毕竟B样条我狠狠优化过，贝塞尔貌似只能搞dp计算组合数打表。
    case PathSmoothType::Bezier:
        Curve::Bezier::PiecewiseSmoothCurve(raw_path, smooth_path, params_.search.path_smooth.T_STEP);
        break;

    // 使用B样条曲线进行平滑
    // 测试结果：不错。
    //         1. 效果很好，曲线平滑，作用在全局，控制点均匀分布。
    //         2. 速度快。
    case PathSmoothType::BSpline:
        Curve::BSpline::SmoothCurve(raw_path, smooth_path, 4, params_.search.path_smooth.T_STEP);
        break;

    default:
        break;
    }
    auto end_time = std::chrono::steady_clock::now();

    helper_.search.path_smooth.smooth_path_size = smooth_path.size();
    helper_.search.path_smooth.cost_time = (end_time - start_time).count() / 1000000.0;
    // 保存info信息时，和之前类似，全部正确的转换到真实坐标系下。
    // 但从此处开始，后续的工作全部都不需要栅格整数点，而是使用离散点，因此在此处消除掉所有0.5的偏移，但分辨率不变，只有在最后输出时才乘以分辨率。
    std::for_each(smooth_path.begin(), smooth_path.end(), [this](cv::Point2d & p)
        {
            p.x += 0.5;
            p.y += 0.5;
            this->helper_.search.path_smooth.smooth_path.emplace_back(p.x * res_ + ori_x_, p.y * res_ + ori_y_);
        });
    
    return true;
}

bool TSHAstar::optimizeDiscretePointsPath(const std::vector<cv::Point2d> & path, Path::ReferencePath::Ptr & reference_path)
{
    auto start_time = std::chrono::steady_clock::now();

    // 将原始离散点转换成参考线数据类型，并进行均匀采样
    double length=0;
    for(std::size_t i=1;i<path.size();++i) length+=cv::norm(path[i]-path[i-1]);
    if(length<=1e-6) return false;
    Path::ReferencePath::Ptr raw_reference_path =
        std::make_shared<Path::ReferencePath>(path, std::min(params_.search.path_optimization.S_INTERVAL / res_, length/10.0));
    
    // 插入起点和终点部分的Dubins曲线，特殊处理，使得参考线更加符合运动学约束
    // const double dubins_sample_spacing = params_.search.path_optimization.DUBINS_INTERVAL / res_;
    // const double dubins_sample_length = std::min(params_.search.path_optimization.DUBINS_LENGTH / res_, raw_reference_path->GetLength() * 0.5);
    // const size_t dubins_sample_size = std::ceil(dubins_sample_length / dubins_sample_spacing);
    // Curve::Dubins dubins(params_.search.path_optimization.DUBINS_RADIUS / res_, 1.0 / res_);

    // Path::ReferencePath::Ptr concat_reference_path;
    // if (raw_reference_path->GetLength() > params_.search.path_optimization.DUBINS_RADIUS / res_ * 2.5)
    // {
    //     // 起点部分使用dubins
    //     const std::array<double, 3> start = { start_point_.x, start_point_.y, start_yaw_ };
    //     double min_length_start = std::numeric_limits<double>::max();
    //     double min_s_start = 0;
    //     Curve::Dubins::DubinsPath min_length_path_start;
    //     for (size_t i = 1; i < dubins_sample_size; ++i)
    //     {
    //         const double s = i * dubins_sample_spacing;
    //         const Path::PathNode s_node = raw_reference_path->GetPathNode(s);
    //         const std::array<double, 3> s_end = { s_node.x, s_node.y, s_node.theta };

    //         const Curve::Dubins::DubinsPath temp_path = dubins.Path(start, s_end);
    //         const double total_length = temp_path.RealLength() + raw_reference_path->GetLength() - s;
    //         if (total_length < min_length_start)
    //         {
    //             min_length_start = total_length;
    //             min_length_path_start = temp_path;
    //             min_s_start = s;
    //         }
    //     }
    //     // 终点部分使用dubins
    //     // 这部分使用反向dubins，从终点end出发，到路中间点。因此需要将“起点”和“终点”的yaw分别加上pi，再进行dubins。
    //     const std::array<double, 3> end = { end_point_.x,   end_point_.y,   end_yaw_ + M_PI };
    //     double min_length_end = std::numeric_limits<double>::max();
    //     double min_s_end = 0;
    //     Curve::Dubins::DubinsPath min_length_path_end;
    //     for (size_t i = 1; i < dubins_sample_size; ++i)
    //     {
    //         const double s = raw_reference_path->GetLength() - i * dubins_sample_spacing;
    //         const Path::PathNode s_node = raw_reference_path->GetPathNode(s);
    //         const std::array<double, 3> s_start = { s_node.x, s_node.y, s_node.theta + M_PI };

    //         const Curve::Dubins::DubinsPath temp_path = dubins.Path(end, s_start);
    //         const double total_length = temp_path.RealLength() + s;
    //         if (total_length < min_length_end)
    //         {
    //             min_length_end = total_length;
    //             min_length_path_end = temp_path;
    //             min_s_end = s;
    //         }
    //     }

    //     // 路径拼接
    //     const std::vector<std::array<double, 3>> start_concat_path = dubins.SegmentPath(min_length_path_start, start);
    //     const std::vector<std::array<double, 3>> end_concat_path = dubins.SegmentPath(min_length_path_end, end);
    //     std::vector<cv::Point2d> concat_path;
    //     concat_path.reserve(start_concat_path.size() + end_concat_path.size() + raw_reference_path->GetPathNodes().size());
    //     for (auto it = start_concat_path.begin(); it < start_concat_path.end(); ++it)
    //     {
    //         const std::array<double, 3> & p = *it;
    //         concat_path.emplace_back(p[0], p[1]);
    //     }
    //     for (double s_temp = min_s_start; s_temp < min_s_end - 0.05; s_temp += raw_reference_path->GetSInterval())
    //     {
    //         Path::PathNode n = raw_reference_path->GetPathNode(s_temp);
    //         concat_path.emplace_back(n.x, n.y);
    //     }
    //     for (auto it = end_concat_path.rbegin(); it < end_concat_path.rend(); ++it)
    //     {
    //         const std::array<double, 3> & p = *it;
    //         concat_path.emplace_back(p[0], p[1]);
    //     }

    //     // 生成新的参考路径
    //     concat_reference_path = std::make_shared<Path::ReferencePath>(concat_path, params_.search.path_optimization.S_INTERVAL / res_);
    // }
    // else
    // {
    //     const std::array<double, 3> start = { start_point_.x, start_point_.y, start_yaw_ };
    //     const std::array<double, 3> end   = { end_point_.x,   end_point_.y,   end_yaw_ };
    //     const Curve::Dubins::DubinsPath dubins_path = dubins.Path(start, end);
    //     const std::vector<std::array<double, 3>> dubins_points = dubins.SegmentPath(dubins_path, start);
        
    //     std::vector<cv::Point2d> path;
    //     path.reserve(dubins_points.size() + 1);
    //     for (const std::array<double, 3> & p : dubins_points)
    //     {
    //         path.emplace_back(p[0], p[1]);
    //     }
    //     path.emplace_back(end[0], end[1]);
    //     concat_reference_path = std::make_shared<Path::ReferencePath>(path, params_.search.path_optimization.S_INTERVAL / res_ * 0.5);
    // }

    // 使用离散点对参考线通过数值优化进行平滑。
    const std::array<double, 3> weights = { params_.search.path_optimization.REF_WEIGTH_SMOOTH,
                                            params_.search.path_optimization.REF_WEIGTH_LENGTH,
                                            params_.search.path_optimization.REF_WEIGTH_DEVIATION};
    Smoother::DiscretePointSmoother smoother(weights, params_.search.path_optimization.REF_BUFFER_DISTANCE / res_);
    if (!smoother.Solve(raw_reference_path, reference_path))
    {
        return false;
    }
    auto end_time = std::chrono::steady_clock::now();

    // 保存辅助信息
    helper_.search.path_optimization.cost_time = (end_time - start_time).count() / 1000000.0;
    helper_.search.path_optimization.sample_path = raw_reference_path->GetPath();
    helper_.search.path_optimization.sample_path_size = helper_.search.path_optimization.sample_path.size();
    helper_.search.path_optimization.sample_path_length = raw_reference_path->GetLength();
    helper_.search.path_optimization.optimized_path = reference_path->GetPath();
    helper_.search.path_optimization.optimized_path_size = helper_.search.path_optimization.optimized_path.size();
    helper_.search.path_optimization.optimized_path_length = reference_path->GetLength();
    std::for_each(helper_.search.path_optimization.sample_path.begin(),
                  helper_.search.path_optimization.sample_path.end(), 
                  [this](cv::Point2d & p)
        {
            p.x = p.x * res_ + ori_x_;
            p.y = p.y * res_ + ori_y_;
        });
    std::for_each(helper_.search.path_optimization.optimized_path.begin(),
                  helper_.search.path_optimization.optimized_path.end(), 
                  [this](cv::Point2d & p)
        {
            p.x = p.x * res_ + ori_x_;
            p.y = p.y * res_ + ori_y_;
        });
    
    return true;
}

void TSHAstar::calCostInSampleNodes(std::vector<std::vector<SampleNode>> & sample_nodes, const size_t lon_idx, const size_t lat_idx)
{
    if (lon_idx == 0 || !sample_nodes[lon_idx][lat_idx].is_feasible)
    {
        return;
    }

    const double lateral_sample_range   = params_.sample.path_sample.LATERAL_SAMPLE_RANGE / res_;
    const double dp_warning_distance    = params_.sample.path_dp.WARNING_DISTANCE / res_;
    const double dp_weight_offset       = params_.sample.path_dp.WEIGHT_OFFSET;
    const double dp_weight_obstacle     = params_.sample.path_dp.WEIGHT_OBSTACLE;
    const double dp_weight_angle_change = params_.sample.path_dp.WEIGHT_ANGLE_CHANGE;
    const double dp_weight_angle_diff   = params_.sample.path_dp.WEIGHT_ANGLE_DIFF;

    SampleNode & curr_node = sample_nodes[lon_idx][lat_idx];
    double self_cost = 0.0;

    // 1. 偏离代价。根据当前点偏离对应参考点的程度算出。
    self_cost += (dp_weight_offset * std::abs(curr_node.l) / lateral_sample_range);
    // 2. 障碍物代价。根据当前点距离最近不可碰撞障碍物的距离算出。
    if (curr_node.dis_to_obs < dp_warning_distance)     // 过近的碰撞范围已经在采样时设置为不可通过，此处只需要判断是否较近即可
    {
        self_cost += (dp_weight_obstacle * Math::Lerp(1.0, 0.0, curr_node.dis_to_obs / dp_warning_distance));
    }
    // 该采样点与上一层所有采样点依次连接比较，使用dp找出最优路径。
    double min_cost = std::numeric_limits<double>::max();
    for (SampleNode & prev_node : sample_nodes[lon_idx - 1])
    {
        if (!prev_node.is_feasible)     // 跳过上一个不可通过的点
        {
            continue;
        }
        if (std::abs(curr_node.l - prev_node.l) > 4 * (curr_node.s - prev_node.s))  // 角度变化过大，则跳过
        {
            continue;
        }

        // 前向欧拉法确定该采样点处的朝向角度
        const double heading = std::atan2(curr_node.y - prev_node.y, curr_node.x - prev_node.x);
        // 3. 角度变化代价。根据当前点与上一层采样点的角度差异算出。转换[0, 1]的系数再乘以权重。
        const double angle_change_cost = (dp_weight_angle_change * std::abs(Math::NormalizeAngle(heading - prev_node.heading)) / M_PI_2);
        // 4. 角度差异代价。根据当前点与参考点的角度差异算出。转换[0, 1]的系数再乘以权重。
        const double angle_diff_cost = (dp_weight_angle_diff * std::abs(Math::NormalizeAngle(heading - curr_node.theta)) / M_PI_2);

        // 使用dp判断代价
        const double curr_cost = self_cost + angle_change_cost + angle_diff_cost;
        const double total_cost = curr_cost + prev_node.cost;
        if (total_cost < min_cost)
        {
            min_cost = total_cost;
            curr_node.heading = heading;
            curr_node.parent = &prev_node;
        }
    }
    // 记录最小代价路径。
    curr_node.cost = min_cost;
}

bool TSHAstar::findPathTunnel(const Path::ReferencePath::Ptr & reference_path, std::vector<std::pair<double, double>> & tunnel_bounds,
                             std::vector<double> & sample_s, double buffer_cells)
{
    // 此处转换后全部都是以栅格为单位，和之前的坐标也保持一致
    const double longitudial_sample_spacing = params_.sample.path_sample.LONGITUDIAL_SAMPLE_SPACING / res_;
    // Limit the retry lattice width to keep finer sampling bounded.
    const auto & sample = params_.sample.path_sample;
    const auto & dp = params_.sample.path_dp;
    const bool retry = buffer_cells > 0;
    const double lateral_sample_spacing = retry ? std::min(sample.LATERAL_SAMPLE_SPACING / res_, 0.5)
                                                : sample.LATERAL_SAMPLE_SPACING / res_;
    const double lateral_sample_range = (retry ? std::min(sample.LATERAL_SAMPLE_RANGE, 2.0)
                                               : sample.LATERAL_SAMPLE_RANGE) / res_;
    const double dp_collision_distance = dp.COLLISION_DISTANCE / res_ + buffer_cells;
    const double dp_bound_check_interval = retry ? std::min(dp.BOUND_CHECK_INTERVAL / res_, 0.25)
                                                  : dp.BOUND_CHECK_INTERVAL / res_;

    // 1. 沿参考系进行均匀纵向撒点，并记录撒点位置的状态信息
    auto time_t1 = std::chrono::steady_clock::now();
    std::vector<std::vector<SampleNode>> sample_nodes;
    // 1.1 对路径点进行均匀纵向撒点
    tunnel_bounds.clear();
    sample_s.clear();
    const double length = reference_path->GetLength();
    if (!std::isfinite(length) || length <= 0.0 ||
        !std::isfinite(longitudial_sample_spacing) || longitudial_sample_spacing <= 0.0 ||
        !std::isfinite(lateral_sample_spacing) || lateral_sample_spacing <= 0.0 ||
        !std::isfinite(lateral_sample_range) || lateral_sample_range <= 0.0 ||
        !std::isfinite(dp_bound_check_interval) || dp_bound_check_interval <= 0.0) return false;
    // Include s=0 explicitly. Bounds and smoothing must use these exact same
    // stations, including the shorter final interval.
    std::vector<double> s_list{0.0};
    while (s_list.back() < length)
    {
        double next_s = std::min(s_list.back() + longitudial_sample_spacing, length);
        if (next_s + longitudial_sample_spacing * 0.5 > length) next_s = length;
        if (next_s <= s_list.back() || s_list.size() >= 100000) return false;
        s_list.emplace_back(next_s);
    }
    // 1.2 车辆固定是参考线的起点，因此撒点第一列特殊处理
    const Path::PathNode & start_path_node = reference_path->GetPathNode(0.0);
    SampleNode start_node;
    start_node.s = 0.0;
    start_node.l = 0.0;
    start_node.x = start_point_.x;
    start_node.y = start_point_.y;
    start_node.heading = start_yaw_;
    start_node.theta = start_path_node.theta;
    start_node.kappa = start_path_node.kappa;
    start_node.dis_to_obs = sample_map_.GetDistance(start_node.x, start_node.y);
    start_node.is_feasible = sample_map_.IsInside(start_node.x, start_node.y) &&
        start_node.dis_to_obs >= dp_collision_distance;
    if (!start_node.is_feasible) return false;
    start_node.cost = 0.0;
    start_node.parent = nullptr;
    sample_nodes.emplace_back();
    sample_nodes.back().emplace_back(std::move(start_node));
    // 1.3 对路径点进行均匀切向撒点，并根据障碍物距离信息、曲线几何信息给出可通行判断
    // 外循环：获取纵向点
    for (size_t i = 1; i < s_list.size(); i++)
    {
        sample_nodes.emplace_back();
        const Path::PathNode ref_path_node = reference_path->GetPathNode(s_list[i]);

        // Only the requested endpoint (l=0) is a terminal candidate.
        std::vector<double> offsets;
        if (i + 1 == s_list.size()) offsets.push_back(0.0);
        else {
            for (double l = -lateral_sample_range; l < lateral_sample_range; l += lateral_sample_spacing)
                offsets.push_back(l);
        }
        for (double accumulated_l : offsets)
        {
            SampleNode curr_node;
            Path::PointXY curr_xy = Path::Utils::SLtoXY(
                { ref_path_node.s, accumulated_l }, { ref_path_node.x, ref_path_node.y }, ref_path_node.theta);
            curr_node.s = ref_path_node.s;
            curr_node.l = accumulated_l;
            curr_node.x = curr_xy.x;
            curr_node.y = curr_xy.y;
            curr_node.theta = ref_path_node.theta;
            curr_node.kappa = ref_path_node.kappa;

            curr_node.dis_to_obs = sample_map_.IsInside(curr_node.x, curr_node.y) ?
                sample_map_.GetDistance(curr_node.x, curr_node.y) : -1.0;
            const double ref_r = 1 / ref_path_node.kappa;
            curr_node.is_feasible = !((curr_node.dis_to_obs < dp_collision_distance) ||         // 当前点离障碍物过近，则直接不可通过
                                      (ref_path_node.kappa < 0 && accumulated_l < ref_r) ||     // 或者撒点位置已经超过了路径的曲率中心（意味着点可能会倒退），也不可通过
                                      (ref_path_node.kappa > 0 && accumulated_l > ref_r));
            sample_nodes.back().emplace_back(curr_node);
        }
    }
    helper_.sample.path_sample.lon_points_size = sample_nodes.size();
    helper_.sample.path_sample.lat_points_size = sample_nodes.back().size();

    // 2. 使用动态规划在可通行的点之间寻找符合运动学约束的最小代价路径
    auto time_t2 = std::chrono::steady_clock::now();
    for (size_t lon_idx = 1; lon_idx < sample_nodes.size(); lon_idx++)
    {
        for (size_t lat_idx = 0; lat_idx < sample_nodes[lon_idx].size(); lat_idx++)
        {
            calCostInSampleNodes(sample_nodes, lon_idx, lat_idx);
        }
    }

    // 3. 从最后一列寻找代价最低的点作为终点
    SampleNode * end_node = nullptr;
    double min_cost = std::numeric_limits<double>::max();
    for (SampleNode & last_node : sample_nodes.back())
    {
        if (last_node.cost < min_cost)
        {
            min_cost = last_node.cost;
            end_node = &last_node;
        }
    }
    if (!end_node)
    {
        return false;
    }

    // 4. 回溯路径，从终点到起点，记录路径点确定的上下边界值
    auto time_t3 = std::chrono::steady_clock::now();
    tunnel_bounds.resize(sample_nodes.size());
    tunnel_bounds.clear();
    helper_.sample.path_dp.dp_path.resize(sample_nodes.size());
    helper_.sample.path_dp.dp_path.clear();
    helper_.sample.path_dp.lower_bound.resize(sample_nodes.size());
    helper_.sample.path_dp.lower_bound.clear();
    helper_.sample.path_dp.upper_bound.resize(sample_nodes.size());
    helper_.sample.path_dp.upper_bound.clear();
    while (end_node)
    {
        // 对应参考点
        const Path::PathNode ref_node = reference_path->GetPathNode(end_node->s);

        // 确定下边界
        double lower_bound = end_node->l;
        while (lower_bound > -lateral_sample_range)
        {
            lower_bound -= dp_bound_check_interval;
            Path::PointSL sl(end_node->s, lower_bound);
            Path::PointXY xy = Path::Utils::SLtoXY(sl, { ref_node.x, ref_node.y }, ref_node.theta);
            if (!sample_map_.IsInside(xy.x, xy.y) ||                            // 此处点已经不在地图内部
                sample_map_.GetDistance(xy.x, xy.y) < dp_collision_distance)    // 或者此处点发生了碰撞，则认为上次结果即为边界
            {
                lower_bound += dp_bound_check_interval;
                break;
            }
        }

        // 确定上边界
        double upper_bound = end_node->l;
        while (upper_bound < lateral_sample_range)
        {
            upper_bound += dp_bound_check_interval;
            Path::PointSL sl(end_node->s, upper_bound);
            Path::PointXY xy = Path::Utils::SLtoXY(sl, { ref_node.x, ref_node.y }, ref_node.theta);
            if (!sample_map_.IsInside(xy.x, xy.y) ||                            // 此处点已经不在地图内部
                sample_map_.GetDistance(xy.x, xy.y) < dp_collision_distance)    // 或者此处点发生了碰撞，则认为上次结果即为边界
            {
                upper_bound -= dp_bound_check_interval;
                break;
            }
        }
        
        // 保存结果数据
        tunnel_bounds.emplace_back(lower_bound, upper_bound);
        helper_.sample.path_dp.dp_path.emplace_back(end_node->x, end_node->y);
        Path::PointSL lower_sl(end_node->s, lower_bound);
        Path::PointXY lower_xy = Path::Utils::SLtoXY(lower_sl, { ref_node.x, ref_node.y }, ref_node.theta);
        helper_.sample.path_dp.lower_bound.emplace_back(lower_xy.x, lower_xy.y);
        Path::PointSL upper_sl(end_node->s, upper_bound);
        Path::PointXY upper_xy = Path::Utils::SLtoXY(upper_sl, { ref_node.x, ref_node.y }, ref_node.theta);
        helper_.sample.path_dp.upper_bound.emplace_back(upper_xy.x, upper_xy.y);
        end_node = end_node->parent;
    }
    std::reverse(tunnel_bounds.begin(), tunnel_bounds.end());
    if (tunnel_bounds.size() != s_list.size() ||
        tunnel_bounds.front().first > 0.0 || tunnel_bounds.front().second < 0.0 ||
        tunnel_bounds.back().first > 0.0 || tunnel_bounds.back().second < 0.0) return false;
    tunnel_bounds.front() = {0.0, 0.0};
    tunnel_bounds.back() = {0.0, 0.0};
    sample_s = s_list;
    std::reverse(helper_.sample.path_dp.dp_path.begin(), helper_.sample.path_dp.dp_path.end());
    std::reverse(helper_.sample.path_dp.lower_bound.begin(), helper_.sample.path_dp.lower_bound.end());
    std::reverse(helper_.sample.path_dp.upper_bound.begin(), helper_.sample.path_dp.upper_bound.end());
    for (size_t i = 0; i < helper_.sample.path_dp.dp_path.size(); ++i)
    {
        helper_.sample.path_dp.dp_path[i].x = helper_.sample.path_dp.dp_path[i].x * res_ + ori_x_;
        helper_.sample.path_dp.dp_path[i].y = helper_.sample.path_dp.dp_path[i].y * res_ + ori_y_;

        helper_.sample.path_dp.lower_bound[i].x = helper_.sample.path_dp.lower_bound[i].x * res_ + ori_x_;
        helper_.sample.path_dp.lower_bound[i].y = helper_.sample.path_dp.lower_bound[i].y * res_ + ori_y_;

        helper_.sample.path_dp.upper_bound[i].x = helper_.sample.path_dp.upper_bound[i].x * res_ + ori_x_;
        helper_.sample.path_dp.upper_bound[i].y = helper_.sample.path_dp.upper_bound[i].y * res_ + ori_y_;
    }
    

    auto time_t4 = std::chrono::steady_clock::now();
    helper_.sample.path_sample.cost_time   = (time_t2 - time_t1).count() / 1000000.0;
    helper_.sample.path_dp.dp_cost_time    = (time_t3 - time_t2).count() / 1000000.0;
    helper_.sample.path_dp.bound_cost_time = (time_t4 - time_t3).count() / 1000000.0;
    helper_.sample.path_dp.total_cost_time = (time_t4 - time_t2).count() / 1000000.0;
    return true;
}

bool TSHAstar::optimizePiecewiseJerkPath(const Path::ReferencePath::Ptr & reference_path, const std::vector<std::pair<double, double>> & bounds,
                                       const std::vector<double> & sample_s, std::vector<cv::Point2d> & optimized_path, bool & retryable, double time_limit_sec, bool soft)
{
    // 设置权重等参数
    const std::array<double, 4> lateral_weights   = { params_.sample.path_qp.WEIGHT_L,
                                                             params_.sample.path_qp.WEIGHT_DL,
                                                             params_.sample.path_qp.WEIGHT_DDL,
                                                             params_.sample.path_qp.WEIGHT_DDDL };
    const double center_weight                    =   params_.sample.path_qp.WEIGHT_CENTER;
    const std::array<double, 3> end_state_weights = { params_.sample.path_qp.WEIGHT_END_STATE_L,
                                                             params_.sample.path_qp.WEIGHT_END_STATE_DL,
                                                             params_.sample.path_qp.WEIGHT_END_STATE_DDL };

    const double lateral_sample_range   = params_.sample.path_sample.LATERAL_SAMPLE_RANGE / res_;
    const double dl_limit               = params_.sample.path_qp.DL_LIMIT;
    const double vehicle_kappa_max      = params_.sample.path_qp.VEHICLE_KAPPA_MAX * res_;
    const double center_deviation_thres = params_.sample.path_qp.CENTER_DEVIATION_THRESHOLD / res_;
    const double center_bounds_thres    = params_.sample.path_qp.CENTER_BOUNDS_THRESHOLD / res_;
    const double center_obs_coeff       = params_.sample.path_qp.CENTER_OBS_COEFFICIENT;

    Smoother::PiecewiseJerkSmoother smoother(lateral_weights, center_weight, end_state_weights,
                                             lateral_sample_range, dl_limit, vehicle_kappa_max,
                                             center_deviation_thres, center_bounds_thres, center_obs_coeff);

    // 传入求解数据进行求解
    auto start_time = std::chrono::steady_clock::now();
    optimized_path.clear();
    if (!smoother.Solve(reference_path, bounds, sample_s, { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 }, optimized_path, &retryable, time_limit_sec,
                        soft ? params_.map.recovery_max_curvature * res_ : 0.0))
    {
        return false;
    }

    // Feasible lateral samples alone do not prove their connecting segments
    // are free. Validate the published polyline in grid coordinates before
    // converting it to map coordinates. Keep the current DP clearance policy;
    // footprint checks still belong to the local planner.
    const double clearance = params_.sample.path_dp.COLLISION_DISTANCE / res_;
    for (size_t i = 1; i < optimized_path.size(); ++i)
    {
        const cv::Point2d from = optimized_path[i - 1];
        const cv::Point2d to = optimized_path[i];
        const double length = cv::norm(to - from);
        if (!std::isfinite(length) || length > 100000.0)
        {
            optimized_path.clear();
            return false;
        }
        const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.25)));
        cv::Point2d previous = from;
        for (int step = 0; step <= steps; ++step)
        {
            const cv::Point2d p = from + (to - from) * (static_cast<double>(step) / steps);
            if (!sample_map_.IsInside(p.x, p.y) ||
                sample_map_.GetDistance(p.x, p.y) < clearance ||
                (params_.map.continuous_terrain && (params_.map.retry_corridors || params_.map.soft_curvature) &&
                 !sample_map_.ClearCellBox(previous, p, clearance)))
            {
                if (soft) std::cout << "Soft QP path failed clearance check\n";
                retryable = true;
                optimized_path.clear();
                return false;
            }
            previous = p;
        }
    }
    auto end_time = std::chrono::steady_clock::now();

    // 转换坐标
    std::for_each(optimized_path.begin(), optimized_path.end(), [this](cv::Point2d & p)
        {
            p.x = p.x * res_ + ori_x_;
            p.y = p.y * res_ + ori_y_;
        });

    helper_.sample.path_qp.path_size = optimized_path.size();
    helper_.sample.path_qp.cost_time = (end_time - start_time).count() / 1000000.0;
    return true;
}
// ========================= TSHAstar =========================

// ⣿⣿⣿⠟⠛⠛⠻⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⡟⢋⣩⣉⢻⣿⣿⣿⣿
// ⣿⣿⣿⠀⣿⣶⣕⣈⠹⠿⠿⠿⠿⠟⠛⣛⢋⣰⠣⣿⣿⠀⣿⣿⣿⣿
// ⣿⣿⣿⡀⣿⣿⣿⣧⢻⣿⣶⣷⣿⣿⣿⣿⣿⣿⠿⠶⡝⠀⣿⣿⣿⣿
// ⣿⣿⣿⣷⠘⣿⣿⣿⢏⣿⣿⣋⣀⣈⣻⣿⣿⣷⣤⣤⣿⡐⢿⣿⣿⣿
// ⣿⣿⣿⣿⣆⢩⣝⣫⣾⣿⣿⣿⣿⡟⠿⠿⠦⠀⠸⠿⣻⣿⡄⢻⣿⣿
// ⣿⣿⣿⣿⣿⡄⢻⣿⣿⣿⣿⣿⣿⣿⣿⣶⣶⣾⣿⣿⣿⣿⠇⣼⣿⣿
// ⣿⣿⣿⣿⣿⣿⡄⢿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⡟⣰⣿⣿⣿
// ⣿⣿⣿⣿⣿⣿⠇⣼⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⢀⣿⣿⣿⣿
// ⣿⣿⣿⣿⣿⠏⢰⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⢸⣿⣿⣿⣿
// ⣿⣿⣿⣿⠟⣰⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⠀⣿⣿⣿⣿
// ⣿⣿⣿⠋⣴⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⡄⣿⣿⣿⣿
// ⣿⣿⠋⣼⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⣿⡇⢸⣿⣿⣿
