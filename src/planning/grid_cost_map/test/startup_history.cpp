#include "grid_cost_map/startup_history.h"
#include <stdexcept>
using Gate = temporal_obstacle::StartupHistory;
using A = Gate::Action;
int main()
{
  Gate g;
  auto step = [&](int ms, double y, A expected, bool trusted=true, double yaw=0.) {
    if (g.observe(int64_t(ms)*1000000, 8.97, y, yaw, trusted) != expected)
      throw std::runtime_error("unexpected startup history transition");
  };
  step(100,-.604,A::Seed);
  step(405,.096,A::Reseed);
  step(502,.10,A::Seed);
  step(601,.103,A::Confirm);
  step(1200,2.,A::Locked);
  step(800,0,A::Locked,false);
  g = {};
  step(50,0,A::Wait,false);
  step(100,0,A::Seed);
  step(200,0,A::Seed);
  step(200,0,A::Wait);
  step(300,0,A::Seed);
  step(501,0,A::Seed);
  step(601,0,A::Reseed,true,3.13);
  step(701,0,A::Seed,true,-3.13);
  step(801,0,A::Confirm,true,3.14);
}
