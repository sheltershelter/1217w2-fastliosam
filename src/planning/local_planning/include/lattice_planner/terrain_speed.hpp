#pragma once

namespace terrain_speed
{
// Risk in [0, 1], signed concavity in [-1, 1]. Negative gives a convex speed cap.
// Only for longitudinal speed. Lateral grip remains linear.
constexpr double longitudinalFactor(double risk, double reduction, double concavity)
{
    const double shaped = risk - concavity * risk * (1.0 - risk);
    return 1.0 - reduction * shaped;
}
}
