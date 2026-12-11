#include "lattice_planner/terrain_slope.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>

namespace
{
void require(bool okay, const char * message)
{
    if (!okay) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}
bool near(double a, double b) { return std::abs(a - b) < 1e-8; }
}

int main()
{
    using namespace terrain_slope;
    const SlopeParams params;
    const double ten = 10.0 * kRadiansPerDegree;
    double roll, pitch, speed, lateral;
    require(computeDirectionalRollPitch(-std::sin(ten), 0, std::cos(ten), 0, roll, pitch) &&
        near(roll, 0) && near(pitch, ten), "positive x slope should be uphill");
    require(effectiveAcceleration(0.5, pitch, params.climb_ref_mps2) < 0.5,
        "uphill should reduce acceleration");
    require(computeDirectionalRollPitch(std::sin(ten), 0, std::cos(ten), 0, roll, pitch) &&
        near(roll, 0) && near(pitch, -ten), "negative x slope should be downhill");
    require(applySlopeSpeedLimits(roll, pitch, params, 0.8, 0.3, 0.8, 1.0, speed, lateral) &&
        speed < 0.8 && effectiveDeceleration(0.4, pitch, params.brake_ref_mps2) < 0.4,
        "downhill should reduce speed and braking allowance");
    const double twelve = 12.0 * kRadiansPerDegree;
    require(computeDirectionalRollPitch(0, -std::sin(twelve), std::cos(twelve), 0, roll, pitch) &&
        near(roll, twelve) && near(pitch, 0), "positive y slope should be left higher");
    require(applySlopeSpeedLimits(roll, pitch, params, 0.8, 0.3, 0.8, 1.0, speed, lateral) &&
        speed < 0.8 && lateral < 0.8, "side slope should reduce speed and lateral acceleration");
    const double sixteen = 16.0 * kRadiansPerDegree;
    require(computeDirectionalRollPitch(0, -std::sin(sixteen), std::cos(sixteen), 0, roll, pitch) &&
        !applySlopeSpeedLimits(roll, pitch, params, 0.8, 0.3, 0.8, 1.0, speed, lateral),
        "16 degree side slope should be rejected");
    require(computeDirectionalRollPitch(0, -std::sin(sixteen), std::cos(sixteen),
        90.0 * kRadiansPerDegree, roll, pitch) && near(roll, 0) && near(pitch, sixteen),
        "rotating the heading should turn the side slope into an uphill grade");
    require(!computeDirectionalRollPitch(0, std::numeric_limits<double>::quiet_NaN(), 1, 0,
        roll, pitch), "invalid normal must not constrain the envelope");
}
