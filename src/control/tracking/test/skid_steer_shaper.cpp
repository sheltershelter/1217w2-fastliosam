#include "tracking/skid_steer_shaper.hpp"

#include <cmath>
#include <initializer_list>
#include <iostream>
#include <limits>

int main()
{
  using tracking_shaper::shape_angular_command;
  constexpr double dead = 0.03;
  constexpr double gain = 1.6;
  const auto check = [](bool ok, const char * message) {
    if (!ok) std::cerr << message << '\n';
    return ok;
  };
  bool ok = true;
  for (const double w : {-0.3, -0.08, -0.03, 0.0, 0.03, 0.08, 0.3})
    ok &= check(shape_angular_command(w, 0.0, 1.0) == w, "identity");
  for (const double w : {-dead, -0.015, 0.0, 0.015, dead})
    ok &= check(shape_angular_command(w, dead, gain) == 0.0, "deadband");
  const double next = std::nextafter(dead, 1.0);
  for (const double sign : {-1.0, 1.0}) {
    const double w = sign * shape_angular_command(sign * next, dead, gain);
    ok &= check(w > 0.0 && w < 1e-14, "continuity at deadband");
  }
  const double raw[] = {0.05, 0.08, 0.15, 0.20};
  const double expected[] = {0.032, 0.080, 0.192, 0.272};
  for (int i = 0; i < 4; ++i) {
    const double pos = shape_angular_command(raw[i], dead, gain);
    const double neg = shape_angular_command(-raw[i], dead, gain);
    ok &= check(std::abs(pos - expected[i]) < 1e-12 && neg == -pos, "gain and symmetry");
  }
  ok &= check(std::isnan(shape_angular_command(std::numeric_limits<double>::quiet_NaN(), dead, gain)),
    "NaN passthrough");
  return ok ? 0 : 1;
}
