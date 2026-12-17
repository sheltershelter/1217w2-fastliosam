#pragma once

#include "lattice_planner/scout_hardware.hpp"

namespace scout_hardware
{
// Only the W2 recovery profile uses these stationary tolerances.
// Match the float used by ChassisSpeedCallback at the inclusive speed boundary.
inline constexpr float alignment_speed_limit = .10f;
inline constexpr double stationary_yaw_limit = .10;
inline constexpr double stationary_displacement_limit = .10;

inline bool stationaryWheel(float speed, double yaw_rate)
{
    return std::abs(speed) <= alignment_speed_limit && std::abs(yaw_rate) <= stationary_yaw_limit;
}

inline bool stationaryDisplacement(double dx, double dy)
{
    return std::hypot(dx,dy) <= stationary_displacement_limit;
}

// Coverage at one sampled center, independent of total displacement from start.
struct AlignmentProbe {
    static constexpr double radius = .30;
    static constexpr double center_margin = .05;
    bool center_clear = false;
    bool body_clear = false;
    bool touched_unknown = false;
    bool missing_coverage = false;
};

inline AlignmentProbe probeAlignment030(const std::vector<std::int8_t> & grid, int rows, int cols,
                                        double ox, double oy, double res, double x, double y,
                                        double heading, double turn, bool allow_partial_unknown = false,
                                        bool skip_unknown_ratio = false)
{
    AlignmentProbe result;
    const auto clear = [&](double a, double b) {
        SweepDiagnostics disk;
        if (knownClearDisk(grid, rows, cols, ox, oy, res, a, b, AlignmentProbe::radius, 50,
                           allow_partial_unknown ? &disk : nullptr)) return true;
        // Even without a ratio limit, every disk needs positive-area ground
        // coverage. Unknown cells never count as clear or mask a high cost.
        result.touched_unknown |= disk.unknown > 0;
        result.missing_coverage = disk.valid && !disk.high_cost && disk.unknown > 0 && !disk.clear_cells;
        // Inclusive 20% limit: U / (K + U) <= 1/5 iff 4U <= K.
        return allow_partial_unknown && disk.valid && !disk.high_cost && disk.clear_cells > 0 &&
               (skip_unknown_ratio || 4LL * disk.unknown_cells_inside <= disk.clear_cells);
    };
    constexpr double pi = 3.14159265358979323846;
    if (!std::isfinite(heading) || !std::isfinite(turn) || std::abs(turn) > pi + 1e-6) return result;
    result.center_clear = clear(x, y);
    if (!result.center_clear) return result;
    // One disk at each quadrant center of the nominal 0.696 x 0.580 m body.
    // A quadrant fits within 0.227 m. At 1 deg sampling the nearest sample
    // moves its center by at most 0.002 m, still inside the 0.30 m disk.
    constexpr double a = .696 / 4, b = .580 / 4;
    constexpr double step = pi / 180;
    constexpr double available = AlignmentProbe::radius - AlignmentProbe::center_margin;
    static_assert((a*a + b*b)*(1+step/2)*(1+step/2) < available*available);
    const int count = std::max(1, static_cast<int>(std::ceil(std::abs(turn)/step)));
    for (int i = 0; i <= count; ++i) {
        const double angle = heading + turn * i / count;
        const double c = std::cos(angle), s = std::sin(angle);
        for (double dx : {-a, a})
            for (double dy : {-b, b})
                if (!clear(x + c*dx - s*dy, y + s*dx + c*dy)) return result;
    }
    result.body_clear = true;
    return result;
}

// (x,y) is the original pivot in the grid-time vehicle frame. The vehicle
// center at grid time is (0,0), and (now_x,now_y) is its latest projection.
inline bool alignmentClear(const std::vector<std::int8_t> & grid, int rows, int cols,
                           double ox, double oy, double res, double x, double y,
                           double heading, double turn, double outer_radius, bool four_disks,
                           SweepDiagnostics & outer, AlignmentProbe & probe, double high_cost_radius = 0.0,
                           double max_drift = .05, double now_x = 0, double now_y = 0,
                           bool allow_partial_unknown = false, bool skip_unknown_ratio = false)
{
    probe = {};
    outer = {};
    if (!four_disks)
        return knownClearDisk(grid, rows, cols, ox, oy, res, x, y, outer_radius, 50, &outer);
    if (high_cost_radius == 0.0) high_cost_radius = outer_radius;
    if (!(max_drift > 0 && max_drift <= .50) || !(high_cost_radius >= .50) ||
        !std::isfinite(outer_radius) || !(outer_radius > 0.0) ||
        !(std::hypot(x, y) <= max_drift) || !(std::hypot(now_x-x, now_y-y) <= max_drift)) return false;
    const auto clear_at = [&](double cx, double cy) {
        outer = {};
        if (cx - outer_radius <= ox || cy - outer_radius <= oy ||
            cx + outer_radius >= ox + cols*res || cy + outer_radius >= oy + rows*res) return false;
        knownClearDisk(grid, rows, cols, ox, oy, res, cx, cy, high_cost_radius, 50, &outer);
        if (!outer.valid || outer.high_cost) return false;
        const bool earlier_unknown = probe.touched_unknown;
        probe = probeAlignment030(grid, rows, cols, ox, oy, res, cx, cy, heading, turn,
                                  allow_partial_unknown, skip_unknown_ratio);
        probe.touched_unknown |= earlier_unknown;
        return probe.body_clear;
    };
    if (!clear_at(x,y)) return false;
    if (max_drift <= AlignmentProbe::center_margin) return true;
    // Cover both segments, not just their endpoints. At every intermediate
    // center the nearest checked center is within the proven 5 cm margin.
    const auto segment = [&](double ax, double ay, double bx, double by) {
        const int n = static_cast<int>(std::ceil(std::hypot(bx-ax, by-ay) /
                                                 (2 * AlignmentProbe::center_margin)));
        for (int i = 1; i <= n; ++i) {
            const double t = double(i) / n;
            if (!clear_at(ax + t*(bx-ax), ay + t*(by-ay))) return false;
        }
        return true;
    };
    return segment(x,y,0,0) && segment(0,0,now_x,now_y);
}
}  // namespace scout_hardware
