#pragma once
#include <cmath>

namespace tracking_shaper
{
inline double shape_angular_command(double raw_w, double deadband_radps, double gain)
{
  if (!std::isfinite(raw_w)) return raw_w;
  const double mag = std::abs(raw_w);
  if (mag <= deadband_radps) return 0.0;
  return std::copysign((mag - deadband_radps) * gain, raw_w);
}
}  // namespace tracking_shaper
