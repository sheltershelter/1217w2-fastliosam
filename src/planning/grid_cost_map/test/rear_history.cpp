#include "grid_cost_map/rear_history_review.h"
#include <stdexcept>

using namespace temporal_obstacle;
using P = RearHistoryReview::Point;

namespace
{
constexpr int64_t step = 100000000LL;
const Cell source{-3,2}, center{-2,1};
const tf2::Transform pose(tf2::Quaternion(0,0,0,1), P(.20,.10,0));
const P origin(-.003,0,.5525);
const std::vector<P> support{{-1.05,.75,.3},{-1.05,.75,.6},{-1.05,.75,.9}};
void check(bool result, const char * reason)
{
  if (!result) throw std::runtime_error(reason);
}
std::vector<P> far(bool duplicates=false)
{
  std::vector<P> returns;
  for (const auto & p : support)
    for (int i=-1;i<=1;++i)
      returns.push_back(origin+2*(p-origin)+P(0,duplicates ? 0. : i*.008,0));
  return returns;
}
struct Trial {
  ObstacleMemory memory;
  RearHistoryReview review;
  void hit(int n, const std::vector<P> & cloud=support)
  {
    const auto t=n*step;
    auto * e=memory.hit(source,t,true,true);
    Bounds b;
    b.add(-.85,.85);
    e->obstacle.observe(t,1,b,true);
    review.scan(t,pose,cloud,{{source,-1.05,.75}},memory,true);
  }
  bool test(int n, const std::vector<P> & cloud, bool trusted=true)
  {
    review.scan(n*step,pose,cloud,{},memory,trusted);
    return review.retainPrior(-.75,.45,center,source,*memory.find(source));
  }
  Trial() { for (int i=1;i<=3;++i) hit(i); }
};
}

int main()
{
  const auto rays=far();
  Trial valid;
  for (int n=149;n<157;++n) check(!valid.test(n,rays),"premature retention");
  check(valid.test(157,rays),"five confirmations missing");
  check(valid.memory.find(source)->hard==3*step,"source hard record modified");
  check(!valid.review.retainPrior(-.75,.45,source,source,*valid.memory.find(source)),"own key");
  auto conflict=rays;
  conflict.emplace_back(-.75,.45,.30);
  check(!valid.test(158,conflict),"new near return");
  for(int n=159;n<=166;++n) check(!valid.test(n,rays),"carried votes across conflict");
  check(valid.test(167,rays),"reconfirmation");
  check(!valid.test(168,rays,false),"untrusted input");
  check(!valid.test(169,rays),"carried votes across outage");
  check(!valid.test(172,rays),"timestamp gap");
  valid.hit(173);
  check(!valid.test(174,rays),"new hard observation");
  Trial low, repeat, absent, direct, partial;
  auto floor=support;
  floor.emplace_back(-1.05,.75,.05);
  low.hit(4,floor);
  auto near=support;
  near.emplace_back(-.91,.61,.4);
  direct.hit(4,near);
  partial.review.clear();
  for(int i=5;i<=7;++i) partial.hit(i);
  for (int n=160;n<180;++n) {
    check(!low.test(n,rays),"low returns");
    check(!repeat.test(n,far(true)),"duplicate directions");
    check(!absent.test(n,{}),"blind timeout");
    check(!direct.test(n,rays),"close support");
    check(!partial.test(n,rays),"forgot source history");
  }
}
