#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace temporal_obstacle
{
// World XY bounds of measured returns, including the projection onto the ground.
// Never shrink while any event in the same cell remains in the history window.
struct Bounds
{
  double xmin = std::numeric_limits<double>::infinity();
  double xmax = -std::numeric_limits<double>::infinity();
  double ymin = std::numeric_limits<double>::infinity();
  double ymax = -std::numeric_limits<double>::infinity();

  void add(double x, double y)
  {
    xmin = std::min(xmin, x);
    xmax = std::max(xmax, x);
    ymin = std::min(ymin, y);
    ymax = std::max(ymax, y);
  }

  bool valid() const
  {
    return xmin <= xmax && ymin <= ymax && std::isfinite(xmin + xmax + ymin + ymax);
  }
};

// c is the projected center, u and v are the two projected half-edges.
struct Footprint
{
  double x, y, ux, uy, vx, vy;

  bool disjoint(const Bounds & b, double margin) const
  {
    if (!b.valid() || !(margin >= 0) || !std::isfinite(x+y+ux+uy+vx+vy+margin) ||
        std::abs(ux*vy-uy*vx) < 1e-10) return false;
    const double dx = (b.xmin+b.xmax)*0.5 - x, dy = (b.ymin+b.ymax)*0.5 - y;
    const double hx = (b.xmax-b.xmin)*0.5, hy = (b.ymax-b.ymin)*0.5;
    // Project both shapes onto each separating axis. Boundary contact vetoes.
    const auto separated = [&](double nx, double ny) {
      return std::abs(dx*nx + dy*ny) > hx*std::abs(nx) + hy*std::abs(ny) +
          std::abs(ux*nx+uy*ny) + std::abs(vx*nx+vy*ny) + margin*std::hypot(nx,ny) + 1e-9;
    };
    return separated(1,0) || separated(0,1) || separated(-uy,ux) || separated(-vy,vx);
  }
};

struct History
{
  Bounds returns;
  int64_t last = 0, confirmed = 0, uncertain = 0;

  void observe(int64_t stamp, int64_t oldest, const Bounds & b, bool reliable)
  {
    if (last < oldest) *this = History{};
    if (last > 0 && stamp > last && stamp - last <= 500000000LL) confirmed = stamp;
    if (!reliable || !b.valid()) uncertain = stamp;
    if (b.valid()) {
      returns.add(b.xmin, b.ymin);
      returns.add(b.xmax, b.ymax);
    }
    last = stamp;
  }

  // This can only exclude a neighboring cell from a *coarse* historical veto.
  // It never clears a return or creates ground evidence.
  bool neighborOnly(const Footprint & area, int64_t now, int64_t oldest,
                    int64_t hard, bool paired_exact) const
  {
    constexpr double trial_margin_m = 0.10;
    return paired_exact && oldest > 0 && last >= oldest && now - last > 500000000LL &&
        hard < oldest && confirmed < oldest && uncertain < oldest &&
        area.disjoint(returns, trial_margin_m);
  }
};
}  // namespace temporal_obstacle
