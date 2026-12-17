#include "grid_cost_map/temporal_obstacle_review.h"
#include <iostream>
#include <limits>

int main()
{
  using namespace temporal_obstacle;
  int failures = 0;
  const auto check = [&](bool ok, const char * what) {
    if (!ok) { std::cerr << what << '\n'; ++failures; }
  };
  constexpr int64_t sec = 1000000000LL, t = 20*sec, now = t+sec, oldest = now-15*sec;
  Bounds b;
  b.add(0.372,0.421);
  b.add(0.452,0.498);
  const Footprint direct{.45,.45,.15,0,0,.15}, adjacent{.45,.15,.15,0,0,.15};
  History h;
  h.observe(t,oldest,b,true);
  check(!h.neighborOnly(direct,now,oldest,0,true), "direct returns remain blocked");
  check(h.neighborOnly(adjacent,now,oldest,0,true), "separate adjacent cell");
  check(!h.neighborOnly(adjacent,t+sec/2,oldest,0,true), "initial hold");
  check(!h.neighborOnly(adjacent,now,oldest,oldest,true), "hard veto after hard replay window");
  check(!h.neighborOnly(adjacent,now,oldest,0,false), "incomplete scan or fallback");
  check(!h.neighborOnly({.45,.171,.15,0,0,.15},now,oldest,0,true), "margin contact");
  check(!h.neighborOnly({.45,.15,.12,.09,-.09,.12},now,oldest,0,true), "rotated overlap");
  check(!h.neighborOnly({.45,.15,0,0,0,0},now,oldest,0,true), "degenerate pose");
  h.observe(t,oldest,b,true);
  check(h.neighborOnly(adjacent,now,oldest,0,true), "duplicate is not confirmation");
  h.observe(t+sec/10,oldest,b,true);
  check(!h.neighborOnly(adjacent,now,oldest,0,true), "multi-frame cluster remains blocked");
  h.observe(t+20*sec,t+5*sec,b,true);
  check(h.neighborOnly(adjacent,t+21*sec,t+6*sec,0,true), "independent later event");
  History bad;
  bad.observe(t,oldest,b,false);
  check(!bad.neighborOnly(adjacent,now,oldest,0,true), "fallback at acquisition");
  bad.observe(t+sec,oldest,b,true);
  check(!bad.neighborOnly(adjacent,now+sec,oldest,0,true), "do not erase uncertainty");
  Bounds c;
  c.add(.45,.31);
  History multi;
  multi.observe(t,oldest,c,true);
  multi.observe(t+sec,oldest,b,true);
  check(!multi.neighborOnly(adjacent,now+sec,oldest,0,true), "earlier point remains protected");
  // Sweep point locations through a rotated cell and its margin.
  for (int i = -25; i <= 25; ++i) for (int j = -25; j <= 25; ++j) {
    Bounds point;
    point.add(.008*i-.006*j,.006*i+.008*j);
    if (std::hypot(std::max(0,std::abs(i)-15),std::max(0,std::abs(j)-15)) <= 10)
      check(!Footprint{0,0,.12,.09,-.09,.12}.disjoint(point,.1), "guarded point lost");
  }
  return failures == 0 ? 0 : 1;
}
