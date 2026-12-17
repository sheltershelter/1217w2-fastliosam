#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace scout_hardware
{
struct PassCorridor {
    double rear_edge;
    double half_width;
};

inline PassCorridor passCorridor(bool footprint, bool recovery_limits, double radius,
                                 double front_spacing, double rear_spacing, double margin)
{
    return footprint ? PassCorridor{-(rear_spacing + radius), radius + margin} :
        PassCorridor{-(front_spacing + radius), recovery_limits ? radius + 0.90 : 1.50};
}

inline bool cellOverlapsPassCorridor(double x, double y, double resolution,
                                     PassCorridor corridor, double forward_edge)
{
    return x + resolution > corridor.rear_edge && x < forward_edge &&
        y < corridor.half_width && y + resolution > -corridor.half_width;
}

// Check the farthest point of each longitudinal Voronoi interval at the side
// of the rectangle. This includes the corners and covers gaps between circles.
inline bool chassisCoveredByThreeCircles(double half_length, double half_width,
                                       double front_spacing, double rear_spacing, double radius)
{
    if (!(half_length > 0 && half_width > 0 && radius > 0 &&
          front_spacing >= 0 && rear_spacing >= 0)) return false;
    for (double x : {-half_length, half_length, 0.0,
                     std::clamp(-rear_spacing / 2, -half_length, half_length),
                     std::clamp(front_spacing / 2, -half_length, half_length)}) {
        const double dx = std::min({std::abs(x + rear_spacing), std::abs(x), std::abs(x - front_spacing)});
        if (std::hypot(dx, half_width) > radius) return false;
    }
    return true;
}

class FrontOccupiedIndex
{
public:
    void reset(int rows, int cols, double origin_x, double origin_y, double resolution)
    {
        cols_ = cols;
        res_ = resolution;
        origin_x_ = origin_x;
        origin_y_ = origin_y;
        mask_.assign(static_cast<std::size_t>(rows) * cols, 0);
        r0_ = rows; r1_ = -1;
        c0_ = cols; c1_ = -1;
    }

    void addCell(int r, int c, double x, double y)
    {
        mask_[static_cast<std::size_t>(r) * cols_ + c] = 1;
        if (r1_ < 0) {
            min_x_ = x; max_x_ = x + res_;
            min_y_ = y; max_y_ = y + res_;
        } else {
            min_x_ = std::min(min_x_, x); max_x_ = std::max(max_x_, x + res_);
            min_y_ = std::min(min_y_, y); max_y_ = std::max(max_y_, y + res_);
        }
        r0_ = std::min(r0_, r); r1_ = std::max(r1_, r);
        c0_ = std::min(c0_, c); c1_ = std::max(c1_, c);
    }

    bool intersectsCircle(double px, double py, double radius) const
    {
        if (r1_ < 0) return false;
        if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(radius)) return true;
        if (!(radius > 0) || px + radius < min_x_ || px - radius > max_x_ ||
            py + radius < min_y_ || py - radius > max_y_) return false;
        const auto bound = [&](double x, double origin, int lo, int hi, int pad) {
            return static_cast<int>(std::clamp(std::floor((x - origin) / res_) + pad,
                double(lo), double(hi)));
        };
        // Include the immediate neighbor at each edge so rounding at a common
        // cell boundary cannot drop a candidate. The exact circle test decides.
        const int rb = bound(py - radius, origin_y_, r0_, r1_, -1);
        const int re = bound(py + radius, origin_y_, r0_, r1_, 1);
        const int cb = bound(px - radius, origin_x_, c0_, c1_, -1);
        const int ce = bound(px + radius, origin_x_, c0_, c1_, 1);
        const double sq = radius * radius;
        for (int r = rb; r <= re; ++r) {
            const double y = origin_y_ + r * res_;
            const double dy = std::max({y - py, py - y - res_, 0.0});
            for (int c = cb; c <= ce; ++c) {
                if (!mask_[static_cast<std::size_t>(r) * cols_ + c]) continue;
                const double x = origin_x_ + c * res_;
                const double dx = std::max({x - px, px - x - res_, 0.0});
                if (dx * dx + dy * dy < sq) return true;
            }
        }
        return false;
    }

private:
    std::vector<std::uint8_t> mask_;
    int cols_{0}, r0_{0}, r1_{-1}, c0_{0}, c1_{-1};
    double origin_x_{0}, origin_y_{0}, res_{0};
    double min_x_{0}, max_x_{0}, min_y_{0}, max_y_{0};
};

struct SweepDiagnostics {
    int unknown = 0;
    int high_cost = 0;
    bool valid = false;
    double first_x = 0, first_y = 0;
    // Count only positive-area intersections for the partial-coverage policy.
    int clear_cells = 0;
    int unknown_cells_inside = 0;
};

// Unknown cells are not free for an in-place rotation. Check cell boxes,
// including boundary contact, and reject any part outside the observed grid.
inline bool knownClearDisk(const std::vector<std::int8_t> & grid, int rows, int cols,
                           double ox, double oy, double res, double x, double y, double r, int max_cost,
                           SweepDiagnostics * report = nullptr)
{
    if (report) *report = {};
    if (rows <= 0 || cols <= 0 || !(res > 0) || !(r > 0) ||
        !std::isfinite(x + y + r + ox + oy + res) || grid.size() != std::size_t(rows) * cols ||
        x - r <= ox || y - r <= oy || x + r >= ox + cols * res || y + r >= oy + rows * res) return false;
    if (report) report->valid = true;
    const int x0 = std::max(0, int(std::floor((x-r-ox)/res))-1);
    const int x1 = std::min(cols-1, int(std::floor((x+r-ox)/res))+1);
    const int y0 = std::max(0, int(std::floor((y-r-oy)/res))-1);
    const int y1 = std::min(rows-1, int(std::floor((y+r-oy)/res))+1);
    for (int row = y0; row <= y1; ++row) {
        for (int col = x0; col <= x1; ++col) {
            const int cell = grid[std::size_t(row) * cols + col];
            const bool clear = cell >= 0 && cell <= max_cost;
            if (clear && !report) continue;
            const double cx = ox + col * res, cy = oy + row * res;
            const double dx = std::max({cx-x, x-cx-res, 0.0});
            const double dy = std::max({cy-y, y-cy-res, 0.0});
            const double distance_sq = dx*dx + dy*dy;
            if (clear) {
                // Tangency to a known cell alone is not ground coverage.
                if (distance_sq < r*r) ++report->clear_cells;
                continue;
            }
            if (distance_sq <= r*r) {
                if (!report) return false;
                if (!report->unknown && !report->high_cost) {
                    report->first_x = cx + res/2;
                    report->first_y = cy + res/2;
                }
                if (cell == -1) {
                    ++report->unknown;
                    if (distance_sq < r*r) ++report->unknown_cells_inside;
                } else {
                    ++report->high_cost;
                }
            }
        }
    }
    return !report || (!report->unknown && !report->high_cost);
}

}  // namespace scout_hardware
