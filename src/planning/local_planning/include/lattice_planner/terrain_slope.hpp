#pragma once

#include <algorithm>
#include <cmath>

namespace terrain_slope
{
constexpr double kRadiansPerDegree = 0.017453292519943295;

struct SlopeParams
{
    double max_roll_rad = 15.0 * kRadiansPerDegree;
    double max_pitch_rad = 20.0 * kRadiansPerDegree;
    double roll_dead_rad = 5.0 * kRadiansPerDegree;
    double pitch_downhill_dead_rad = 5.0 * kRadiansPerDegree;
    double brake_ref_mps2 = 2.0;
    double climb_ref_mps2 = 3.0;
};

inline bool computeDirectionalRollPitch(double nx, double ny, double nz, double heading_rad,
                                        double & roll_rad, double & pitch_rad)
{
    if (!std::isfinite(nx + ny + nz) || !std::isfinite(heading_rad) || nz <= 0.1) return false;
    const double inv_norm = 1.0 / std::hypot(std::hypot(nx, ny), nz);
    const double c = std::cos(heading_rad), s = std::sin(heading_rad);
    const auto angle = [](double projection) {
        return std::asin(std::max(-1.0, std::min(1.0, projection)));
    };
    pitch_rad = angle(-(nx * c + ny * s) * inv_norm);  // positive uphill
    roll_rad = angle((nx * s - ny * c) * inv_norm);
    return true;
}

inline bool applySlopeSpeedLimits(double roll_rad, double pitch_rad, const SlopeParams & params,
                                  double cruise_speed, double min_speed, double base_lat_acc, double grip,
                                  double & speed_cap, double & eff_lat_acc)
{
    const double abs_roll = std::abs(roll_rad);
    if (abs_roll > params.max_roll_rad || std::abs(pitch_rad) > params.max_pitch_rad) return false;
    const double roll_ratio = std::min(1.0, abs_roll / params.max_roll_rad);
    const double roll_factor = std::max(0.15, 1.0 - roll_ratio * roll_ratio);
    eff_lat_acc = std::max(0.05, base_lat_acc * grip * roll_factor);
    speed_cap = cruise_speed;
    if (abs_roll > params.roll_dead_rad) {
        const double ratio = (abs_roll - params.roll_dead_rad) /
            std::max(1e-3, params.max_roll_rad - params.roll_dead_rad);
        speed_cap = std::min(speed_cap, std::max(min_speed, cruise_speed * (1.0 - 0.60 * ratio)));
    }
    if (pitch_rad < -params.pitch_downhill_dead_rad) {
        const double ratio = (-pitch_rad - params.pitch_downhill_dead_rad) /
            std::max(1e-3, params.max_pitch_rad - params.pitch_downhill_dead_rad);
        speed_cap = std::min(speed_cap, std::max(min_speed, cruise_speed * (1.0 - 0.55 * ratio)));
    }
    return true;
}

inline double effectiveAcceleration(double base_acc, double pitch_rad, double climb_ref_mps2)
{
    if (pitch_rad <= 0.0) return base_acc;
    return base_acc * std::max(0.30, 1.0 - 9.81 * std::sin(pitch_rad) / climb_ref_mps2);
}

inline double effectiveDeceleration(double base_dec, double pitch_rad, double brake_ref_mps2)
{
    if (pitch_rad >= 0.0) return base_dec;
    return base_dec * std::max(0.25, 1.0 + 9.81 * std::sin(pitch_rad) / brake_ref_mps2);
}
}  // namespace terrain_slope
