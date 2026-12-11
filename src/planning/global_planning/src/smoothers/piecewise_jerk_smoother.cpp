#include <cmath>
#include <iostream>
#include "global_planning/smoothers/piecewise_jerk_smoother.h"


namespace Smoother
{
/// @brief 用OSQP求解器求解，起点状态和终点横向位置硬约束，终点导数软约束；采用实际采样间隔构造连续性约束。
/// 代价函数由以下几部分组成：1.偏离代价(l要小)，2.平滑代价(l', l''，l'''要小)，3.居中代价(l要接近上下边界中央)，4.终点代价(l(n - 1)要接近终点)
/// 约束条件：1.边界约束(包含起点约束)，2.连续性约束。
bool PiecewiseJerkSmoother::Solve(const Path::ReferencePath::Ptr & raw_ref_path, const std::vector<std::pair<double, double>> & bounds,
                                  const std::vector<double> & sample_s,
    const std::array<double, 3> & init_state, const std::array<double, 3> & end_state_ref, std::vector<cv::Point2d> & optimized_path) const
{
    optimized_path.clear();
    if (!raw_ref_path || bounds.size()<2 || bounds.size()!=sample_s.size()) return false;
    for(std::size_t i=0;i<bounds.size();++i) {
      if(!std::isfinite(bounds[i].first)||!std::isfinite(bounds[i].second)||
         bounds[i].first>bounds[i].second||!std::isfinite(sample_s[i])||
         sample_s[i]<0||sample_s[i]>raw_ref_path->GetLength()+1e-8||
         (i && sample_s[i]<=sample_s[i-1])) return false;
    }
    for(double v:init_state) if(!std::isfinite(v)) return false;
    for(double v:end_state_ref) if(!std::isfinite(v)) return false;
    if(std::abs(sample_s.front())>1e-8 ||
       std::abs(sample_s.back()-raw_ref_path->GetLength())>1e-8 ||
       init_state[0]<bounds.front().first||init_state[0]>bounds.front().second||
       end_state_ref[0]<bounds.back().first||end_state_ref[0]>bounds.back().second) return false;
    // 0. 变量个数、约束个数
    const size_t point_num = bounds.size();
    const size_t variable_num = 3 * point_num;              // 一个路点包含l, l', l''三个参数（包含起点约束）
    const size_t constraint_num = 3 * point_num             // 3n个针对l, l', l''的边界约束，
                                + 2 * (point_num - 1);      // 2(n-1)个针对l, l'的连续性约束
    // Retain the exact DP stations, including a shorter final interval.
    const double ds = sample_s[1]-sample_s[0];

    // 1. 设置求解器配置
    OsqpEigen::Solver solver;
    solver.settings()->setVerbosity(false);                 // 关闭输出
    solver.settings()->setAbsoluteTolerance(1e-6);
    solver.settings()->setRelativeTolerance(1e-6);
    solver.settings()->setPolish(true);
    solver.settings()->setMaxIteration(20000);
    solver.settings()->setRho(10.0);
    solver.settings()->setWarmStart(true);                  // 开启warm start
    solver.settings()->setTimeLimit(3);                     // 3秒内求解完成，否则返回失败
    solver.data()->setNumberOfVariables(variable_num);      
    solver.data()->setNumberOfConstraints(constraint_num);

    // 2. 设置Hessian矩阵 H/Q
    Eigen::SparseMatrix<double> hessian(variable_num, variable_num);
    // 2.1 l部分系数
    for (size_t i = 0; i < point_num - 1; ++i)
    {
        hessian.insert(i, i) = weight_l_ + weight_center_;
    }
    hessian.insert(point_num - 1, point_num - 1) = weight_l_ + weight_center_ + weight_end_state_[0];
    // 2.2 l'部分系数
    for (size_t i = point_num; i < 2 * point_num - 1; ++i)
    {
        hessian.insert(i, i) = weight_dl_;
    }
    hessian.insert(2 * point_num - 1, 2 * point_num - 1) = weight_dl_ + weight_end_state_[1];
    // 2.3 l''部分系数
    const double ds_square = ds * ds;
    const double ds_square_inv = 1.0 / ds_square;
    // 2.3.1 第一列对角线
    hessian.insert(2 * point_num, 2 * point_num) = weight_ddl_ + weight_dddl_ / std::pow(sample_s[1]-sample_s[0],2);
    // 2.3.2 中间列对角线
    for (size_t i = 2 * point_num + 1; i < 3 * point_num - 1; ++i)
    {
        hessian.insert(i, i) = weight_ddl_ + weight_dddl_ / std::pow(sample_s[i-2*point_num]-sample_s[i-2*point_num-1],2) + weight_dddl_ / std::pow(sample_s[i-2*point_num+1]-sample_s[i-2*point_num],2);
    }
    // 2.3.3 最后一列对角线
    hessian.insert(3 * point_num - 1, 3 * point_num - 1) = weight_ddl_ + weight_dddl_ / std::pow(sample_s.back()-sample_s[point_num-2],2) + weight_end_state_[2];
    // 2.3.4 对角线上方元素
    for (size_t i = 2 * point_num; i < 3 * point_num - 1; ++i)
    {
        // apollo 在这里要*2？
        hessian.insert(i, i + 1) = -weight_dddl_ / std::pow(sample_s[i-2*point_num+1]-sample_s[i-2*point_num],2);
    }
    hessian *= 2;
    if (!solver.data()->setHessianMatrix(hessian))
        return false;

    // 3.设置梯度向量 f/q
    Eigen::VectorXd gradient = Eigen::VectorXd::Zero(variable_num);
    // 3.1 居中代价带来的梯度
    for (size_t i = 0; i < point_num; ++i)
    {
        const double center_l = (bounds[i].first + bounds[i].second) * 0.5;
        if (std::abs(center_l) > center_deviation_thres_ &&
            (-bounds[i].first  < center_bounds_thres_ ||
              bounds[i].second < center_bounds_thres_))
        {
            double w_c = Math::Lerp(0.0, weight_center_, std::abs(center_l) / lateral_sample_range_);
            if (bounds[i].first > 0 || bounds[i].second < 0)
            {
                w_c *= center_obs_coeff_;
            }
            
            gradient(i) += -2.0 * w_c * center_l;
        }
    }
    // 3.2 终点代价带来的梯度
    gradient(point_num - 1) += -2.0 * weight_end_state_[0] * end_state_ref[0];
    gradient(2*point_num - 1) += -2.0 * weight_end_state_[1] * end_state_ref[1];
    gradient(3*point_num - 1) += -2.0 * weight_end_state_[2] * end_state_ref[2];
    if (!solver.data()->setGradient(gradient))
        return false;

    // 4. 设置约束矩阵 A 和 上下线性边界 lb, ub
    Eigen::SparseMatrix<double> linear_matrix(constraint_num, variable_num);
    Eigen::VectorXd lower_bound = Eigen::VectorXd::Zero(constraint_num);
    Eigen::VectorXd upper_bound = Eigen::VectorXd::Zero(constraint_num);
    // 4.1 边界约束
    // 4.1.1 l项
    linear_matrix.insert(0, 0) = 1.0;
    lower_bound(0) = init_state[0];
    upper_bound(0) = init_state[0];
    for (size_t i = 1; i < point_num; ++i)
    {
        linear_matrix.insert(i, i) = 1.0;
        lower_bound[i] = bounds[i].first;
        upper_bound[i] = bounds[i].second;
    }
    lower_bound(point_num-1)=end_state_ref[0];
    upper_bound(point_num-1)=end_state_ref[0];
    // 4.1.2 l'项
    linear_matrix.insert(point_num, point_num) = 1.0;
    lower_bound(point_num) = init_state[1];
    upper_bound(point_num) = init_state[1];
    for (size_t i = point_num + 1; i < 2 * point_num; ++i)
    {
        linear_matrix.insert(i, i) = 1.0;
        lower_bound[i] = -dl_limit_;
        upper_bound[i] =  dl_limit_;
    }
    // 4.1.3 l''项
    linear_matrix.insert(2 * point_num, 2 * point_num) = 1.0;
    lower_bound(2 * point_num) = init_state[2];
    upper_bound(2 * point_num) = init_state[2];
    for (size_t i = 2 * point_num + 1; i < variable_num; ++i)
    {
        linear_matrix.insert(i, i) = 1.0;
        const Path::PathNode ref_node = raw_ref_path->GetPathNode(sample_s[i - 2 * point_num]);
        lower_bound[i] = -vehicle_kappa_max_ - ref_node.kappa;
        upper_bound[i] =  vehicle_kappa_max_ - ref_node.kappa;
    }
    // 4.2 连续性约束
    const size_t vari_l = 0;
    const size_t vari_dl = vari_l + point_num;
    const size_t vari_ddl = vari_dl + point_num;
    const size_t cons_dl = variable_num;            // dl连续性约束在A矩阵中的起始行号
    const size_t cons_l = cons_dl + point_num - 1;  // l连续性约束在A矩阵中的起始行号
    // 4.2.1 l'项
    for (size_t i = 0; i < point_num - 1; ++i)
    {
        const double ds=sample_s[i+1]-sample_s[i];
        linear_matrix.insert(cons_dl + i, vari_dl      + i) = -1.0;
        linear_matrix.insert(cons_dl + i, vari_dl  + 1 + i) =  1.0;
        linear_matrix.insert(cons_dl + i, vari_ddl     + i) = -0.5 * ds;
        linear_matrix.insert(cons_dl + i, vari_ddl + 1 + i) = -0.5 * ds;
        lower_bound(cons_dl + i) = 0.0;
        upper_bound(cons_dl + i) = 0.0;
    }
    // 4.2.1 l项
    for (size_t i = 0; i < point_num - 1; ++i)
    {
        const double ds=sample_s[i+1]-sample_s[i], ds_square=ds*ds;
        linear_matrix.insert(cons_l + i, vari_l       + i) = -1.0;
        linear_matrix.insert(cons_l + i, vari_l   + 1 + i) =  1.0;
        linear_matrix.insert(cons_l + i, vari_dl      + i) = -ds;
        linear_matrix.insert(cons_l + i, vari_ddl     + i) = -ds_square / 3.0;
        linear_matrix.insert(cons_l + i, vari_ddl + 1 + i) = -ds_square / 6.0;
        lower_bound(cons_l + i) = 0.0;
        upper_bound(cons_l + i) = 0.0;
    }
    if (!solver.data()->setLinearConstraintsMatrix(linear_matrix))
        return false;
    if (!solver.data()->setLowerBound(lower_bound))
        return false;
    if (!solver.data()->setUpperBound(upper_bound))
        return false;

    // 5. 求解
    if (!solver.initSolver())
        return false;
    if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError)
        return false;

    // 6. 保存数据
    if (solver.getStatus()!=OsqpEigen::Status::Solved) { std::cerr << "Legacy jerk QP status: " << static_cast<int>(solver.getStatus()) << "\n"; return false; }
    const Eigen::VectorXd & solution = solver.getSolution();
    if(!solution.allFinite()) return false;
    const Eigen::VectorXd actual=linear_matrix*solution;
    if((lower_bound-actual).maxCoeff()>1e-3 || (actual-upper_bound).maxCoeff()>1e-3) return false;
    optimized_path.clear();
    for (size_t i = 0; i < point_num; ++i)
    {
        const Path::PathNode ref_node = raw_ref_path->GetPathNode(sample_s[i]);
        const double lateral=i==0 ? init_state[0] : i+1==point_num ? end_state_ref[0] :
          std::max(bounds[i].first,std::min(bounds[i].second,solution(i)));
        const Path::PointSL sl(ref_node.s, lateral);
        const Path::PointXY xy = Path::Utils::SLtoXY(sl, { ref_node.x, ref_node.y }, ref_node.theta);
        optimized_path.emplace_back(xy.x, xy.y);
    }
    return true;
}


} // namespace Smoother
