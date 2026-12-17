#pragma once

#include <cmath>
#include <cstdint>

namespace temporal_obstacle
{
// Only the initial pose sequence is provisional. Once locked, this gate can
// never discard a confirmed obstacle, even after a long tracking outage.
class StartupHistory
{
public:
  enum class Action { Wait, Seed, Reseed, Confirm, Locked };
  Action observe(int64_t ns, double x, double y, double yaw, bool reliable)
  {
    if (count_ == required) return Action::Locked;
    if (!reliable || ns <= last_ || !std::isfinite(x + y + yaw)) {
      count_ = 0;
      return Action::Wait;
    }
    const bool jump = last_ && (std::hypot(x-x_, y-y_) > .15 ||
        std::abs(std::remainder(yaw-yaw_, 2.0*std::acos(-1.0))) > .10);
    if (jump || ns-last_ > 200000000LL) count_ = 0;
    x_ = x; y_ = y; yaw_ = yaw; last_ = ns;
    if (++count_ == required) return Action::Confirm;
    return jump ? Action::Reseed : Action::Seed;
  }
private:
  static constexpr unsigned required = 3;
  unsigned count_ = 0;
  int64_t last_ = 0;
  double x_ = 0., y_ = 0., yaw_ = 0.;
};
}
