#include "lattice_planner/frenet_lattice.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
// Throw rather than assert: these checks must still run in a Release/NDEBUG build.
void require(bool ok, const char *message)
{
    if (!ok) throw std::runtime_error(message);
}

void near(double actual, double expected, double tol, const char *quantity)
{
    if (!(std::abs(actual - expected) <= tol)) {
        throw std::runtime_error(std::string(quantity) + ": got " + std::to_string(actual) +
                                 ", expected " + std::to_string(expected) +
                                 " +/- " + std::to_string(tol));
    }
}

double angleDiff(double a, double b)
{
    return std::atan2(std::sin(a - b), std::cos(a - b));
}

using namespace frenet_lattice;

ReferenceLine straight(double length = 12.0)
{
    ReferenceLine ref;
    require(ref.Build({{0., 0.}, {length / 2., 0.}, {length, 0.}}), "build straight reference");
    return ref;
}

ReferenceLine arc(double radius)
{
    std::vector<Point2D> samples;
    for (int i = 0; i <= 100; ++i) {
        const double t = 0.016 * i;
        samples.push_back({radius * std::sin(t), radius * (1. - std::cos(t))});
    }
    ReferenceLine ref;
    require(ref.Build(samples), "build circular reference");
    return ref;
}

void roundTrip(const ReferenceLine &ref, double s, double known_kappa)
{
    RefPoint a, projected;
    require(ref.Eval(s, a), "evaluate round-trip station");
    near(a.kappa, known_kappa, 1e-3, "reference curvature");
    const double x = a.x - .36 * std::sin(a.theta), y = a.y + .36 * std::cos(a.theta);
    const double yaw = a.theta - .12, kappa = -.17;
    require(ref.Project(x, y, projected), "project Cartesian pose");
    near(projected.s, s, 1e-4, "projected station");
    FrenetState f;
    require(CartesianToFrenet(projected, x, y, yaw, kappa, f), "Cartesian to Frenet");
    near(f.l, .36, 1e-4, "signed normal offset");
    near(f.dl, (1. - a.kappa * .36) * std::tan(-.12), 1e-4, "lateral slope");
    CartesianPoint p;
    require(FrenetToCartesian(projected, f, p), "Frenet to Cartesian");
    near(std::hypot(p.x - x, p.y - y), 0., 1e-4, "Cartesian position round trip");
    near(angleDiff(p.yaw, yaw), 0., 1e-4, "yaw round trip");
    near(p.kappa, kappa, 1e-3, "curvature round trip");
}

void conversion()
{
    roundTrip(straight(), 3.31, 0.);
    roundTrip(arc(4.), 3.31, .25);
    std::vector<Point2D> samples;
    for (int i = 0; i <= 200; ++i) {
        const double x = .04 * i;
        samples.push_back({x, std::sin(x)});
    }
    ReferenceLine s_curve;
    require(s_curve.Build(samples), "build S curve");
    for (double x : {2.2, 4.6}) {
        RefPoint rp;
        require(s_curve.Project(x, std::sin(x), rp), "locate S curve sample");
        const double kappa = -std::sin(x) / std::pow(1. + std::cos(x) * std::cos(x), 1.5);
        roundTrip(s_curve, rp.s, kappa);
    }
}

void continuity()
{
    const auto ref = straight();
    RefPoint rp;
    FrenetState initial;
    require(ref.Eval(0., rp) && CartesianToFrenet(rp, 0., 0., .15, .30, initial), "get initial derivatives");
    PlanConfig cfg;
    cfg.sample_ds_m = .01;
    const FrenetState knot{4., 1.1, 0., 0.}, goal{8., 0., 0., 0.};
    std::vector<CartesianPoint> left, right;
    double smoothness;
    require(SampleQuinticSegment(ref, initial, knot, cfg, left, smoothness), "initial quintic");
    require(SampleQuinticSegment(ref, knot, goal, cfg, right, smoothness), "return quintic");
    require(left.size() >= 2 && right.size() >= 2, "sampled chords");
    near(left.front().x, 0., 1e-8, "initial x");
    near(left.front().y, 0., 1e-8, "initial y");
    near(angleDiff(left.front().yaw, .15), 0., 1e-6, "initial yaw not discarded");
    near(left.front().kappa, .30, 1e-6, "initial curvature not discarded");
    near(left.back().x, 4., 1e-6, "knot x");
    near(left.back().y, 1.1, 1e-6, "knot y");
    near(std::hypot(left.back().x - right.front().x, left.back().y - right.front().y), 0., 1e-6, "C0 knot");
    near(angleDiff(left.back().yaw, right.front().yaw), 0., 1e-6, "C1 knot");
    near(left.back().kappa, right.front().kappa, 1e-6, "C2 knot");
    near(left.back().kappa, 0., 1e-6, "knot curvature");
    near(right.back().y, 0., 1e-6, "returns to center");
    const auto chordCurvature = [](const CartesianPoint &a, const CartesianPoint &b) {
        return angleDiff(b.yaw, a.yaw) / std::hypot(b.x - a.x, b.y - a.y);
    };
    near(chordCurvature(left[0], left[1]), .30, .02, "curvature next to start");
    near(chordCurvature(left[left.size()-2], left.back()), 0., .02, "left-hand knot curvature");
    near(chordCurvature(right[0], right[1]), 0., .02, "right-hand knot curvature");
}

const CandidatePath &best(const PlanResult &result)
{
    require(result.valid && !result.candidates.empty(), "expected a feasible plan");
    return *std::min_element(result.candidates.begin(), result.candidates.end(),
        [](const CandidatePath &a, const CandidatePath &b) { return a.dp_cost < b.dp_cost; });
}

EdgeEval centerCost(const std::vector<CartesianPoint> &, double target, bool layer2)
{
    // Deterministic synthetic evaluator: prefer small detours, especially at the horizon.
    return {true, (layer2 ? 20. : 1.) * std::abs(target)};
}

// Clip the chord to a closed x-slab and test its interpolated y range. This tests the
// swept polyline instead of relying on the sampler hitting a particular station.
bool crossesBox(const CartesianPoint &a, const CartesianPoint &b,
                double xmin, double xmax, double ymin, double ymax)
{
    double lo = 0., hi = 1.;
    const auto clip = [&](double u, double v, double minval, double maxval) {
        if (u == v) return u >= minval && u <= maxval;
        double t1 = (minval - u) / (v - u), t2 = (maxval - u) / (v - u);
        if (t2 < t1) std::swap(t1, t2);
        lo = std::max(lo, t1); hi = std::min(hi, t2);
        return lo <= hi;
    };
    return clip(a.x, b.x, xmin, xmax) && clip(a.y, b.y, ymin, ymax);
}

void obstacle()
{
    PlanConfig cfg;
    const auto blocked = [](const std::vector<CartesianPoint> &p) {
        for (std::size_t i = 1; i < p.size(); ++i)
            if (crossesBox(p[i-1], p[i], 2.5, 4.5, -.5, .5)) return true;
        return false;
    };
    const auto eval = [&](const std::vector<CartesianPoint> &p, double l, bool second) {
        return blocked(p) ? EdgeEval{false, 0.} : centerCost(p, l, second);
    };
    const auto result = PlanTwoLayer(straight(), 0., 0., 0., 0., cfg, eval);
    const auto &path = best(result);
    require(result.two_layer_used && path.two_layer && result.pruned_eval > 0, "center obstacle prunes edges");
    require(std::abs(path.l1) >= .7 - 1e-8, "enough detour to miss center obstacle");
    near(path.l2, 0., 1e-8, "lowest-cost path recenters");
    for (const auto &c : result.candidates) require(!blocked(c.points), "candidate crosses center obstacle");
    const auto no_exit = PlanTwoLayer(straight(), 0., 0., 0., 0., cfg,
        [](const std::vector<CartesianPoint> &, double, bool second) { return EdgeEval{!second, 0.}; });
    require(no_exit.two_layer_used && !no_exit.feasible_layer1_segments.empty() && no_exit.candidates.empty(),
            "blocked second horizon must not return an unchecked first-layer path");
}

void narrowGap()
{
    // Offline fixture, not a vehicle clearance claim. Two walls occupy x=[3.48,3.52],
    // leaving a 1.10 m opening y=(-.35,.75). Assume an axis-aligned 0.80 m square
    // envelope including margin. Exact swept-square collision is chord vs expanded
    // wall rectangle. Safe center range at the gate is (.05,.35), not a target-ID rule.
    const double h = .40;
    const auto hitsWall = [&](const std::vector<CartesianPoint> &p) {
        for (std::size_t i = 1; i < p.size(); ++i) {
            const auto &a = p[i-1], &b = p[i];
            if (crossesBox(a, b, 3.48-h, 3.52+h, -100.-h, -.35+h) ||
                crossesBox(a, b, 3.48-h, 3.52+h, .75-h, 100.+h)) return true;
        }
        return false;
    };
    const auto eval = [&](const std::vector<CartesianPoint> &p, double l, bool second) {
        return hitsWall(p) ? EdgeEval{false, 0.} : centerCost(p, l, second);
    };
    PlanConfig cfg;
    cfg.layer1_length_m = 3.5;
    cfg.lateral_offsets = {0., .4};
    const auto coarse = PlanTwoLayer(straight(), 0., 0., 0., 0., cfg, eval);
    require(coarse.candidates.empty() && coarse.feasible_layer1_segments.empty() && coarse.pruned_eval >= 2,
            "wall overlap must reject coarse targets 0 and .40");
    cfg.lateral_offsets.push_back(.2);
    const auto fine = PlanTwoLayer(straight(), 0., 0., 0., 0., cfg, eval);
    const auto &winner = best(fine);
    near(winner.l1, .20, 1e-8, "fine target within actual wall clearance");
    require(!hitsWall(winner.points) && winner.two_layer, "entire winning footprint clears walls");
    near(winner.l2, 0., 1e-8, "center after the gate");
}

void folding()
{
    const auto ref = arc(1.5);
    RefPoint rp;
    require(ref.Eval(1.2, rp), "locate inner arc sample");
    near(rp.kappa, 1./1.5, .001, "tight turn curvature");
    const double safe = 1.05, folded = 1.20;
    require(1.-rp.kappa*safe > .25 && 1.-rp.kappa*folded < .25, "straddle folding threshold");
    CartesianPoint p;
    require(FrenetToCartesian(rp, {rp.s, safe, 0., 0.}, p), "inside offset above margin");
    require(!FrenetToCartesian(rp, {rp.s, folded, 0., 0.}, p), "inside offset below margin");
    PlanConfig cfg;
    cfg.max_curvature = 1e5; cfg.max_dkappa_ds = 1e8; // isolate folding, not turn-radius limits
    std::vector<CartesianPoint> edge;
    double energy;
    require(SampleQuinticSegment(ref, {.6,safe,0.,0.}, {1.8,safe,0.,0.}, cfg, edge, energy), "nonfolding edge passes");
    require(!SampleQuinticSegment(ref, {.6,safe,0.,0.}, {1.8,folded,0.,0.}, cfg, edge, energy), "folding edge pruned");
}

void shortReference()
{
    ReferenceLine ref;
    require(ref.Build({{2., -1.}, {3.2, -1.}}), "accept two-point reference");
    near(ref.length(), 1.2, 1e-6, "short reference arc length");
    RefPoint p;
    require(ref.Eval(.7, p), "interpolated short reference");
    near(p.x, 2.7, 1e-6, "interior x"); near(p.y, -1., 1e-6, "interior y");
    bool evaluated_second = false;
    const auto result = PlanTwoLayer(ref, 2.1, -1., 0., 0., PlanConfig{},
        [&](const std::vector<CartesianPoint> &points, double l, bool second) {
            evaluated_second |= second;
            return centerCost(points, l, second);
        });
    const auto &path = best(result);
    require(!evaluated_second && !path.two_layer && !result.two_layer_used, "short remaining distance uses one layer");
    require(path.points.size() >= 2, "short path sampled");
    near(path.points.front().x, 2.1, 1e-5, "short path starts at vehicle");
    near(path.points.back().x, 3.2, 1e-5, "short path ends at goal");

    ReferenceLine ending;
    require(ending.Build({{0., -1.}, {3.5, -1.}}), "build off-center finish reference");
    const PlanConfig cfg;
    const auto offset_plan = PlanTwoLayer(ending, 2., -.55, 0., 0., cfg, centerCost);
    require(offset_plan.valid && !offset_plan.two_layer_used, "short drift correction must remain feasible");
    const auto &approach = best(offset_plan).points;
    near(approach.front().y, -.55, 1e-6, "off-center approach starts at vehicle");
    near(approach.back().x, 3.5, 1e-6, "off-center approach does not extend beyond reference");
    require(std::abs(approach.back().y + 1.) < .45, "move toward the center without forcing terminal equality");
    for (std::size_t i = 0; i < approach.size(); ++i) {
        require(std::abs(approach[i].kappa) <= cfg.max_curvature, "bounded approach curvature");
        if (!i) continue;
        const auto &a = approach[i-1], &b = approach[i];
        require(std::abs(b.kappa-a.kappa) <= cfg.max_dkappa_ds * std::hypot(b.x-a.x,b.y-a.y),
                "bounded approach curvature change");
    }
}

void offCenter()
{
    const auto result = PlanTwoLayer(straight(), 0., 2., 0., 0., PlanConfig{}, centerCost);
    const auto &path = best(result);
    require(path.two_layer && path.points.size() >= 3, "two-layer recovery path");
    near(path.points.front().y, 2., 1e-6, "start at actual offset");
    near(path.points.back().y, 0., 1e-6, "recover to center");
    for (std::size_t i = 1; i < path.points.size(); ++i) {
        const auto &a = path.points[i-1], &b = path.points[i];
        require(b.x > a.x && b.s > a.s, "no backtracking or duplicated knot");
        require(b.y <= a.y + 1e-8 && b.y >= -1e-8, "monotone recovery without overshoot");
    }
}
void slowLimits()
{
    const auto straight_limit = SlowCurveLimits(0,0,.2,.3,.3);
    near(straight_limit.speed,.20,1e-10,"recovery speed cap");
    near(SlowCurveLimits(2,0,.2,.3,.3).speed,.15,1e-10,"yaw rate cap");
    for (double k : {.1,1.2,1.8,2.0}) {
        for (double dk : {0.,4.,8.}) {
            const auto limits = SlowCurveLimits(k,dk,.2,.3,.3);
            const double v=limits.speed;
            require(v>0 && v<=.2 && v*k<=.3+1e-9, "recovery yaw rate");
            require(k*limits.acceleration + v*v*dk <= .3+1e-9, "recovery yaw acceleration");
        }
    }
    require(SlowCurveLimits(NAN,1,.2,.3,.3).speed==0, "invalid curvature");
    require(SlowCurveLimits(2,-1,.2,.3,.3).speed==0, "invalid derivative");
    require(SlowCurveLimits(2,1,.2,0,.3).speed==0, "invalid yaw cap");
}
} // namespace

int main()
{
    const struct { const char *name; void (*run)(); } groups[] = {
        {"coordinate round trips", conversion}, {"quintic continuity", continuity},
        {"center obstacle", obstacle}, {"1.10 m synthetic gap", narrowGap},
        {"folding guard", folding}, {"short reference", shortReference},
        {"off-center recovery", offCenter}, {"slow curve limits",slowLimits}};
    int failures = 0;
    for (const auto &g : groups) {
        try { g.run(); std::cout << "PASS: " << g.name << '\n'; }
        catch (const std::exception &e) {
            ++failures; std::cerr << "FAIL: " << g.name << ": " << e.what() << '\n';
        }
    }
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
