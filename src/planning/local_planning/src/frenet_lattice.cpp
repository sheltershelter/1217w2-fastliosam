#include "lattice_planner/frenet_lattice.hpp"
#include "global_planning/curve/cubic_spline.h"
#include "global_planning/curve/polynomial.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace frenet_lattice {
namespace {
constexpr double kEps = 1e-8;
constexpr double kMinCosHeading = 0.05;
constexpr std::size_t kMaxCells = 50000, kMaxEdgeSamples = 2048, kMaxOffsets = 64;

double clamp(double v, double lo, double hi) { return std::max(lo, std::min(v, hi)); }
bool finite(std::initializer_list<double> args) {
    return std::all_of(args.begin(), args.end(), [](double v) { return std::isfinite(v); });
}
bool good(const FrenetState& f) { return finite({f.s, f.l, f.dl, f.ddl}); }
bool good(const RefPoint& r) { return finite({r.s, r.x, r.y, r.theta, r.kappa, r.dkappa}); }
bool goodGeometry(const PlanConfig& c) {
    return finite({c.sample_ds_m, c.max_curvature, c.max_dkappa_ds, c.min_folding_margin}) &&
        c.sample_ds_m > 0 && c.max_curvature > 0 && c.max_dkappa_ds > 0 && c.min_folding_margin > 0;
}
}

CurveLimits SlowCurveLimits(double peak_k, double peak_dk_ds, double max_speed,
                            double yaw_rate, double yaw_acceleration) {
    if (!finite({peak_k, peak_dk_ds, max_speed, yaw_rate, yaw_acceleration}) ||
        peak_k < 0 || peak_dk_ds < 0 || max_speed <= 0 || yaw_rate <= 0 || yaw_acceleration <= 0)
        return {};
    // |d(v*k)/dt| <= |a*k| + v^2*|dk/ds|. Reserve half the budget for each term.
    const double k = std::max(peak_k, 1e-6);
    return {std::min({max_speed, yaw_rate/k,
                      std::sqrt(0.5*yaw_acceleration/std::max(peak_dk_ds, 1e-6))}),
            0.5*yaw_acceleration/k};
}

struct ReferenceLine::Data {
    Curve::CubicSpline sx, sy;
    // Spline knots are parameterized by chord length u. The true arc length s is
    // generally different. Each LUT interval lies wholly inside one cubic span.
    struct Cell { double u,s,x,y; };
    std::vector<Cell> lut;

    double speed(double u) const { return std::hypot(sx(u,1), sy(u,1)); }
    double arc(double a, double b) const {
        // Three-point Gauss-Legendre quadrature on <= 0.2 m of parameter.
        const double h=(b-a)*.5, m=a+h, q=0.7745966692414834*h;
        return h*(5*speed(m-q)+8*speed(m)+5*speed(m+q))/9;
    }
    bool eval(double u, double s, RefPoint& out) const {
        const double x=sx(u), y=sy(u);
        // At exactly zero CubicSpline evaluates its left extrapolation, not the
        // first cubic (the third derivatives need not agree).
        const double v = u==0 ? std::nextafter(0.0,1.0) : u;
        const double dx=sx(v,1), dy=sy(v,1), ddx=sx(v,2), ddy=sy(v,2);
        const double h=std::hypot(dx,dy);
        if (!finite({x,y,dx,dy,ddx,ddy,h}) || h < kEps) return false;
        const double h2=h*h, k=(dx*ddy-dy*ddx)/(h2*h);
        // dk/ds = (r' cross r''')/|r'|^4 - 3 k (r' dot r'')/|r'|^3.
        out={s,x,y,std::atan2(dy,dx),k,(dx*sy(v,3)-dy*sx(v,3))/(h2*h2)
                                      -3*k*(dx*ddx+dy*ddy)/(h2*h)};
        return good(out);
    }
};

bool ReferenceLine::Build(const std::vector<Point2D>& points) {
    data_.reset();
    if (points.size() < 2 || points.size() > kMaxCells) return false;
    std::vector<cv::Point2d> xs, ys;
    double u=0;
    for (const auto& p : points) {
        if (!finite({p.x,p.y})) return false;
        if (!xs.empty()) {
            const double dist=std::hypot(p.x-xs.back().y,p.y-ys.back().y);
            if (dist < 1e-4) continue;
            u+=dist;
            if (!std::isfinite(u) || u > .2*kMaxCells) return false;
        }
        xs.emplace_back(u,p.x); ys.emplace_back(u,p.y);
    }
    if (xs.size() < 2) return false;
    if (xs.size()==2) { // CubicSpline expects at least three distinct knots.
        xs.insert(xs.begin()+1,{u*.5,xs.front().y+(xs.back().y-xs.front().y)*.5});
        ys.insert(ys.begin()+1,{u*.5,ys.front().y+(ys.back().y-ys.front().y)*.5});
    }
    auto d=std::make_shared<Data>();
    d->sx.SetPoints(xs); d->sy.SetPoints(ys);
    auto& t=d->lut;
    t.push_back({0,0,xs.front().y,ys.front().y});
    for (std::size_t i=1; i<xs.size(); ++i) {
        const double left=xs[i-1].x, width=xs[i].x-left;
        const std::size_t n=static_cast<std::size_t>(std::ceil(width/.2));
        if (t.size()+n > kMaxCells) return false;
        for (std::size_t j=1; j<=n; ++j) {
            const double v=j==n ? xs[i].x : left+width*j/n;
            const double s=t.back().s+d->arc(t.back().u,v);
            const double x=d->sx(v), y=d->sy(v);
            if (!finite({x,y,s}) || s<=t.back().s) return false;
            t.push_back({v,s,x,y});
        }
    }
    data_=std::move(d);
    return true;
}

double ReferenceLine::length() const { return data_ ? data_->lut.back().s : 0.0; }

bool ReferenceLine::Eval(double s, RefPoint& out) const {
    if (!data_ || !std::isfinite(s) || s < -kEps || s > length()+kEps) return false;
    s=clamp(s,0,length());
    const auto& t=data_->lut;
    const auto hi=std::lower_bound(t.begin()+1,t.end(),s,
        [](const Data::Cell& c,double key){return c.s<key;});
    const auto& a=*(hi-1);
    double lo_u=a.u, hi_u=hi->u, u=a.u+(hi->u-a.u)*(s-a.s)/(hi->s-a.s);
    for (int i=0;i<12;++i) {
        const double residual=a.s+data_->arc(a.u,u)-s;
        if (!std::isfinite(residual)) return false;
        if (std::abs(residual)<1e-10) break;
        if (residual>0) hi_u=u; else lo_u=u;
        const double speed=data_->speed(u);
        if (!std::isfinite(speed) || speed<kEps) return false;
        const double next=u-residual/speed;
        u=(next>lo_u && next<hi_u) ? next : (lo_u+hi_u)*.5;
    }
    return data_->eval(u,s,out);
}

bool ReferenceLine::Project(double x, double y, RefPoint& out) const {
    if (!data_ || !finite({x,y})) return false;
    const auto& t=data_->lut;
    double best=std::numeric_limits<double>::infinity(), u=0;
    std::size_t cell=1;
    for (std::size_t i=1;i<t.size();++i) {
        const auto& a=t[i-1]; const auto& b=t[i];
        const double dx=b.x-a.x, dy=b.y-a.y, norm=dx*dx+dy*dy;
        const double f=norm>0 ? clamp(((x-a.x)*dx+(y-a.y)*dy)/norm,0,1) : 0;
        const double d=std::hypot(a.x+f*dx-x,a.y+f*dy-y);
        if (d<best) {best=d; cell=i; u=a.u+f*(b.u-a.u);}
    }
    // Newton on squared Cartesian distance; confine refinement to the local
    // neighborhood selected by the projection LUT (never jump along a hairpin).
    const double lo=t[cell>1 ? cell-2 : 0].u, hi=t[std::min(cell+1,t.size()-1)].u;
    for (int i=0;i<12;++i) {
        const double px=data_->sx(u)-x, py=data_->sy(u)-y;
        const double dx=data_->sx(u,1), dy=data_->sy(u,1);
        const double h=dx*dx+dy*dy+px*data_->sx(u,2)+py*data_->sy(u,2);
        if (!std::isfinite(h) || h <= kEps) break;
        const double next=clamp(u-(px*dx+py*dy)/h,lo,hi);
        if (std::abs(next-u)<1e-10) break;
        u=next;
    }
    const auto b=std::lower_bound(t.begin()+1,t.end(),u,
        [](const Data::Cell& c,double key){return c.u<key;});
    const auto& a=*(b-1);
    return data_->eval(u,a.s+data_->arc(a.u,u),out);
}

bool CartesianToFrenet(const RefPoint& r,double x,double y,double yaw,double kappa,
                       FrenetState& f,double margin) {
    if (!good(r) || !finite({x,y,yaw,kappa,margin}) || margin<=0) return false;
    const double dx=x-r.x, dy=y-r.y, c=std::cos(r.theta), n=std::sin(r.theta);
    if (std::abs(dx*c+dy*n)>1e-3) return false; // clamped to an endpoint outside the path
    const double l=-dx*n+dy*c, A=1-r.kappa*l, delta=yaw-r.theta;
    if (A<margin || std::cos(delta)<kMinCosHeading) return false;
    const double B=A*std::tan(delta), q=std::hypot(A,B), dA=-r.dkappa*l-r.kappa*B;
    // r_path' = A T + B N. Invert the cross-product curvature formula for B'.
    f={r.s,l,B,(kappa*q*q*q-r.kappa*q*q+B*dA)/A};
    return good(f);
}

bool FrenetToCartesian(const RefPoint& r,const FrenetState& f,CartesianPoint& p,double margin) {
    if (!good(r) || !good(f) || !std::isfinite(margin) || margin<=0 || std::abs(r.s-f.s)>1e-6) return false;
    const double A=1-r.kappa*f.l, B=f.dl, q=std::hypot(A,B);
    if (A<margin || A/q<kMinCosHeading) return false;
    const double dA=-r.dkappa*f.l-r.kappa*B;
    const double theta=r.theta+std::atan2(B,A);
    p={r.x-f.l*std::sin(r.theta),r.y+f.l*std::cos(r.theta),r.s,
       std::atan2(std::sin(theta),std::cos(theta)),(r.kappa*q*q+A*f.ddl-B*dA)/(q*q*q),f.l};
    return finite({p.x,p.y,p.yaw,p.kappa});
}

namespace {
bool sampleRefs(const ReferenceLine& ref, double start, double end, const PlanConfig& cfg,
                std::vector<RefPoint>& refs) {
    const double count = std::ceil((end-start)/cfg.sample_ds_m);
    if (!(end-start > kEps) || !std::isfinite(count) || count > kMaxEdgeSamples) return false;
    const auto n = std::max<std::size_t>(2, static_cast<std::size_t>(count));
    refs.resize(n+1);
    for (std::size_t i=0;i<=n;++i)
        if (!ref.Eval(i==n ? end : start+(end-start)*i/n, refs[i])) return false;
    return true;
}

bool sampleSegmentFromRefs(const std::vector<RefPoint>& refs, const FrenetState& start,
                           const FrenetState& end, const PlanConfig& cfg, double poly_length,
                           std::vector<CartesianPoint>& points, double& energy) {
    points.clear();
    energy = 0;
    const double L=poly_length;
    using Condition=std::tuple<double,double,std::size_t>;
    // Rescale the local parameter to [0,1] for short terminal segments.
    const Curve::Polynomial<5> poly(std::array<Condition,6>{{
        {0.,start.l,0},{0.,start.dl*L,1},{0.,start.ddl*L*L,2},
        {1.,end.l,0},{1.,end.dl*L,1},{1.,end.ddl*L*L,2}}});
    points.reserve(refs.size());
    for (const auto& r : refs) {
        const double t=(r.s-start.s)/L;
        CartesianPoint p;
        if (!FrenetToCartesian(r,{r.s,poly(t),poly(t,1)/L,poly(t,2)/(L*L)},p,
                                cfg.min_folding_margin) || std::abs(p.kappa)>cfg.max_curvature) break;
        if (!points.empty()) {
            const auto& prev=points.back();
            const double ds=std::hypot(p.x-prev.x,p.y-prev.y);
            if (ds<1e-6) break;
            const double dk=(p.kappa-prev.kappa)/ds;
            if (std::abs(dk)>cfg.max_dkappa_ds) break;
            energy+=ds*dk*dk;
        }
        points.push_back(p);
    }
    if (points.size()==refs.size() && std::isfinite(energy)) return true;
    points.clear();
    energy=0;
    return false;
}
}

bool SampleQuinticSegment(const ReferenceLine& ref,const FrenetState& start,const FrenetState& end,
                          const PlanConfig& cfg,std::vector<CartesianPoint>& points,double& energy) {
    points.clear();
    energy=0;
    if (!goodGeometry(cfg) || !good(start) || !good(end) ||
        start.s < -kEps || end.s > ref.length()+kEps) return false;
    std::vector<RefPoint> refs;
    return sampleRefs(ref,start.s,end.s,cfg,refs) &&
        sampleSegmentFromRefs(refs,start,end,cfg,end.s-start.s,points,energy);
}

PlanResult PlanTwoLayer(const ReferenceLine& ref,double x,double y,double yaw,double kappa,
                        const PlanConfig& cfg,const EdgeEvaluator& evaluator,
                        bool have_prev,double prev_l1,double prev_l2) {
    PlanResult result;
    if (!goodGeometry(cfg) || !evaluator ||
        !finite({cfg.layer1_length_m,cfg.layer2_length_m,cfg.max_lateral_step_m,cfg.dkappa_weight}) ||
        cfg.layer1_length_m<=0 || cfg.layer2_length_m<=cfg.layer1_length_m ||
        cfg.max_lateral_step_m<=0 || cfg.dkappa_weight<0 ||
        cfg.lateral_offsets.empty() || cfg.lateral_offsets.size()>kMaxOffsets) return result;
    RefPoint r;
    FrenetState start;
    if (!ref.Project(x,y,r) || !CartesianToFrenet(r,x,y,yaw,kappa,start,cfg.min_folding_margin)) return result;
    const double remaining=ref.length()-start.s;
    if (remaining<.25) return result;
    std::vector<double> offsets;
    const auto contains=[&](double value,double tol) {
        return std::any_of(offsets.begin(),offsets.end(),[&](double l){return std::abs(value-l)<tol;});
    };
    for (double l : cfg.lateral_offsets) {
        if (!std::isfinite(l) || std::abs(l)>8) return result;
        if (!contains(l,1e-4)) offsets.push_back(l);
    }
    if (std::abs(start.l)<=5 && offsets.size()<kMaxOffsets && !contains(start.l,.15)) offsets.push_back(start.l);
    const bool two=remaining>=cfg.layer1_length_m+1;
    result.two_layer_used=two;
    const double s1=two ? start.s+cfg.layer1_length_m : ref.length();
    const double s2=std::min(ref.length(),start.s+cfg.layer2_length_m);
    std::vector<RefPoint> refs1,refs2;
    if (!sampleRefs(ref,start.s,s1,cfg,refs1) || (two && !sampleRefs(ref,s1,s2,cfg,refs2))) return result;
    const auto eval=[&](const auto& refs,const FrenetState& from,const FrenetState& to,bool second,double poly_length,
                        std::vector<CartesianPoint>& points,double& energy,double& cost) {
        if (!sampleSegmentFromRefs(refs,from,to,cfg,poly_length,points,energy)) {
            ++result.pruned_geom;
            return false;
        }
        const auto e=evaluator(points,to.l,second);
        cost=e.cost+cfg.dkappa_weight*energy;
        if (!e.feasible || !std::isfinite(cost)) {
            ++result.pruned_eval;
            return false;
        }
        return true;
    };
    std::vector<CandidatePath> first;
    // A short remaining route truncates the curve, rather than forcing all
    // lateral correction into that distance. Never extrapolate past the goal.
    const double first_span = two ? s1-start.s : std::max(s1-start.s,cfg.layer1_length_m);
    for (double l : offsets) {
        CandidatePath edge;
        edge.l1=edge.l2=l;
        if (!eval(refs1,start,{s1,l,0,0},false,first_span,edge.points,edge.dkappa_integral,edge.dp_cost)) continue;
        result.feasible_layer1_segments.push_back(edge.points);
        first.push_back(std::move(edge));
    }
    if (!two) {
        result.candidates=std::move(first);
    } else {
        CandidatePath previous;
        for (double l : offsets) {
            CandidatePath best;
            best.dp_cost=std::numeric_limits<double>::infinity();
            std::vector<CartesianPoint> segment;
            for (const auto& parent : first) {
                if (std::abs(l-parent.l1)>cfg.max_lateral_step_m+1e-9) continue;
                double energy,cost;
                if (!eval(refs2,{s1,parent.l1,0,0},{s2,l,0,0},true,s2-s1,segment,energy,cost)) continue;
                cost+=parent.dp_cost;
                const bool preserve=have_prev && std::abs(l-prev_l2)<.05 && std::abs(parent.l1-prev_l1)<.05;
                if (cost>=best.dp_cost && !preserve) continue;
                auto pair=parent;
                pair.points.insert(pair.points.end(),segment.begin()+1,segment.end());
                pair.l2=l;
                pair.dkappa_integral+=energy;
                pair.dp_cost=cost;
                pair.two_layer=true;
                if (preserve && (previous.points.empty() || cost<previous.dp_cost)) previous=pair;
                if (cost<best.dp_cost) best=std::move(pair);
            }
            if (!best.points.empty()) result.candidates.push_back(std::move(best));
        }
        if (!previous.points.empty() && std::none_of(result.candidates.begin(),result.candidates.end(),
            [&](const auto& c){return c.l1==previous.l1 && c.l2==previous.l2;}))
            result.candidates.push_back(std::move(previous));
    }
    result.valid=!result.candidates.empty();
    return result;
}
} // namespace frenet_lattice
