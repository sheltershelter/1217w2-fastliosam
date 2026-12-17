#include "grid_cost_map/obstacle_memory.h"
#include <iostream>
using namespace temporal_obstacle;

int main()
{
  constexpr int64_t t = 20000000000LL, tick = 100000000LL;
  int failures = 0;
  const auto check = [&](bool ok, const char * message) {
    if (!ok) { std::cerr << message << '\n'; ++failures; }
  };
  const Cell origin{0,0};
  ObstacleMemory memory;
  const auto step = [&](int n, const Cells & hits, const Cells & ground, bool valid=true, bool hard=false) {
    auto stamp = t + n*tick;
    for (Cell c : hits) memory.hit(c,stamp,hard,true);
    Ground observations;
    for (Cell c : ground) observations[c] = {3,0,.01,true};
    return memory.advance(stamp,.30,hits,observations,valid,20*tick,.06);
  };
  for (int n = 0; n <= 5; ++n) {
    auto report = step(n,{{n,0},{n,1}},{origin});
    if (n < 3) check(!report.moving, "insufficient motion");
    if (n == 3) check(report.moving && memory.find(origin), "movement is not clearance");
    if (n == 4) check(memory.find(origin), "two ground scans insufficient");
    if (n == 5) check(report.early == 1 && !memory.find(origin), "departed, reobserved ground");
  }
  step(200, {}, {});
  check(memory.find({0,1}) && memory.find({5,1}), "blind cells survive track and ground expiry");
  step(201, {}, {{5,1}});
  step(202, {}, {{5,1}});
  step(202, {}, {{5,1}}, false);
  step(203, {}, {{5,1}});
  step(204, {}, {{5,1}});
  check(memory.find({5,1}), "duplicate or fallback breaks confirmation");
  step(205, {{4,0}}, {{5,1}});
  step(206, {}, {{5,1}});
  step(207, {}, {{5,1}});
  check(memory.find({5,1}), "neighbor resets confirmation");
  check(step(208, {}, {{5,1}}).reobserved == 1, "static release requires new observations");
  memory.clear();
  for (int i=0; i<8; ++i) {
    auto report = step(i,{{i%2,0},{i%2,1}}, {origin});
    check(!report.moving, "oscillation not movement");
  }
  for (int i=8; i<15; ++i) step(i,{}, {origin});
  check(memory.find(origin), "static obstacle retains full hold");
  memory.clear();
  for (int i=0; i<7; ++i) step(i,{{i,0},{i,1}},{origin},true,true);
  check(memory.find(origin), "hard interval survives motion");
  step(7,{origin},{origin});
  for (int i=8; i<26; ++i) step(i,{}, {origin});
  check(memory.find(origin), "reoccupation cancels old departure");
  memory.clear();
  for (int i=0; i<4; ++i) step(i,{{i,0},{i,1}},{},i!=2);
  for (int i=4; i<10; ++i) step(i,{}, {origin});
  check(memory.find(origin), "unreliable trajectory cannot shorten hold");
  memory.clear();
  for (int i=0; i<4; ++i) step(i,{{i,0},{i,1}},{});
  for (int i=7; i<11; ++i) step(i,{}, {origin});
  check(memory.find(origin), "scan gap invalidates departure even with later ground");
  memory.clear();
  for (int i=0; i<3; ++i) step(i,{{i,0},{i,1}},{});
  check(!step(3,{{3,0},{3,1},{1,0},{1,1}},{}).moving, "ambiguous split breaks the track");
  memory.clear();
  for (int i=0; i<4; ++i) step(i,{{i,0},{i,1}},{});
  step(4,{}, {origin});
  step(5,{}, {origin});
  step(6,{origin},{origin});
  check(memory.find(origin), "latest hit overrides two prior ground confirmations");
  memory.expireLegacy(t+10*tick);
  check(!memory.size(), "legacy expiry");
  const auto sample = [&](int n, unsigned points, double z = 0, bool low = true,
                          bool valid = true, const Cells & hits = Cells{}) {
    const auto stamp = t + n*tick;
    Ground observations;
    if (points) observations[origin] = {points,z,z+.01,low};
    for (Cell c : hits) memory.hit(c,stamp,false,true);
    return memory.advance(stamp,.30,hits,observations,valid,20*tick,.06);
  };
  const auto pending = [&]() {
    memory.clear();
    step(0,{origin},{});
    for (int n=150; n<154; ++n) sample(n,2);
    check(memory.find(origin), "four sparse scans cannot release");
  };
  pending();
  sample(154,0);
  check(memory.find(origin), "no release without current observation");
  auto released = sample(155,1);
  check(released.sparse == 1 && released.reobserved == 1 && !memory.find(origin),
        "nine points on five of six scans");
  pending();
  sample(154,2,.07);
  check(memory.find(origin), "cross-scan height mismatch");
  pending();
  sample(154,2,0,false);
  sample(155,2);
  check(memory.find(origin), "high local cost is not a missed scan");
  pending();
  sample(154,0,0,true,true,{{-1,1}});
  sample(155,2);
  check(memory.find(origin), "neighbor hit during dropout clears sparse evidence");
  pending();
  sample(154,2,0,true,false);
  sample(155,2);
  check(memory.find(origin), "unreliable scan resets sparse evidence");
  pending();
  sample(153,2);
  sample(154,2);
  check(memory.find(origin), "a repeated timestamp cannot count twice");
  pending();
  sample(154,0);
  sample(155,0);
  sample(156,2);
  check(memory.find(origin), "cannot bridge long ground dropout");
  pending();
  sample(154,2,0,true,true,{origin});
  sample(155,2);
  check(memory.find(origin), "new hit cancels sparse votes");
  memory.clear();
  step(0,{origin},{});
  for (int n=145;n<=150;++n) sample(n,2);
  check(memory.find(origin), "no pre-hold votes without departure");
  memory.clear();
  step(0,{origin},{});
  for (int n=151;n<=156;++n) sample(n,n==155 ? 100 : 1);
  check(memory.find(origin), "one dense scan cannot provide nine votes");
  memory.clear();
  for (int n=0;n<4;++n) step(n,{{n,0},{n,1}},{});
  for (int n=4;n<=7;++n) sample(n,2);
  released = sample(8,2);
  check(released.early == 1 && released.sparse == 1, "tracked departure allows sparse review");
  memory.clear();
  for (int n=0;n<4;++n) step(n,{{n,0},{n,1}},{},true,true);
  for (int n=4;n<=12;++n) sample(n,2);
  check(memory.find(origin), "hard hold prevents sparse release");
  for (int64_t gap : {tick / 2, tick * 3 / 2}) {
    memory.clear();
    step(0,{origin},{});
    for (int i=0; i<6; ++i)
      memory.advance(t+160*tick+i*gap,.30,{},{{origin,{2,0,.01,true}}},true,20*tick,.06);
    check(memory.find(origin), "too short or too long for sparse confirmation");
  }
  pending();
  memory.advance(t+154*tick,.30,{},{{origin,{2,0,.08,true}}},true,20*tick,.06);
  sample(155,2);
  check(memory.find(origin), "a rough scan interrupts the window");
  return failures ? 1 : 0;
}
