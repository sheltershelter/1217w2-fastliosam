#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

namespace frenet_lattice {

struct Point2D { double x{}, y{}; };
// s and every s derivative here refer to true reference arc length, not spline parameter.
struct RefPoint { double s{}, x{}, y{}, theta{}, kappa{}, dkappa{}; };
struct FrenetState { double s{}, l{}, dl{}, ddl{}; };
struct CartesianPoint { double x{}, y{}, s{}, yaw{}, kappa{}, l{}; };

class ReferenceLine {
public:
    bool Build(const std::vector<Point2D>& points);
    double length() const;
    bool Eval(double s, RefPoint& out) const;
    bool Project(double x, double y, RefPoint& out) const;
private:
    struct Data;
    std::shared_ptr<const Data> data_;
};

bool CartesianToFrenet(const RefPoint& ref, double x, double y, double yaw, double kappa,
                       FrenetState& out, double min_folding_margin = 0.25);
bool FrenetToCartesian(const RefPoint& ref, const FrenetState& state, CartesianPoint& out,
                       double min_folding_margin = 0.25);

struct PlanConfig {
    double layer1_length_m{4.0}, layer2_length_m{8.0}; // Both measured from the start.
    double sample_ds_m{0.10}, max_curvature{1.2}, max_dkappa_ds{4.0};
    double max_lateral_step_m{2.4}, min_folding_margin{0.25}, dkappa_weight{0.10};
    std::vector<double> lateral_offsets{0, .2,-.2, .4,-.4, .7,-.7, 1.1,-1.1,
                                       1.6,-1.6, 2.2,-2.2, 2.9,-2.9, 3.6,-3.6};
};

// Limits for a continuous, forward-only recovery. Zero speed means reject.
struct CurveLimits { double speed{}, acceleration{}; };
CurveLimits SlowCurveLimits(double peak_k, double peak_dk_ds, double max_speed,
                            double yaw_rate, double yaw_acceleration);

bool SampleQuinticSegment(const ReferenceLine& ref, const FrenetState& start, const FrenetState& end,
                          const PlanConfig& cfg, std::vector<CartesianPoint>& points, double& dkappa_integral);
struct EdgeEval { bool feasible{}; double cost{}; };
using EdgeEvaluator = std::function<EdgeEval(const std::vector<CartesianPoint>&, double target_l, bool is_layer2)>;
struct CandidatePath {
    std::vector<CartesianPoint> points;
    double l1{}, l2{}, dkappa_integral{}, dp_cost{};
    bool two_layer{};
};
struct PlanResult {
    bool valid{}, two_layer_used{}; // two_layer_used: second horizon requested, even if blocked.
    std::vector<CandidatePath> candidates;
    std::vector<std::vector<CartesianPoint>> feasible_layer1_segments;
    std::size_t pruned_geom{}, pruned_eval{};
};
PlanResult PlanTwoLayer(const ReferenceLine& ref, double x, double y, double yaw, double kappa,
                        const PlanConfig& cfg, const EdgeEvaluator& evaluator,
                        bool have_prev = false, double prev_l1 = 0.0, double prev_l2 = 0.0);

} // namespace frenet_lattice
