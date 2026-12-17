#include "lattice_planner/terrain_speed.hpp"
#include <cmath>
#include <initializer_list>

int main()
{
    using terrain_speed::longitudinalFactor;
    for (double c : {-1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0}) {
        auto cap = [c](double r) { return 0.8 * longitudinalFactor(r, 0.85, c); };
        if (cap(0) != 0.8 || std::abs(cap(1) - 0.12) > 1e-12) return 1;
        double last = cap(0), slope = 0;
        for (int i = 1; i <= 1000; ++i) {
            const double r = i / 1000.0;
            const double linear = 0.8 * (1 - 0.85 * r);
            const double v = cap(r), delta = v - last;
            if (c == 0 && v != linear) return 2;
            if (!(delta < 0 && (v - linear) * c >= 0 && std::abs(v - linear) <= 0.17 * std::abs(c) + 1e-12)) return 3;
            if (c > 0 && delta >= slope) return 4;
            if (c < 0 && i > 1 && delta <= slope) return 5;
            last = v;
            slope = delta;
        }
    }
    return std::abs(0.8 * longitudinalFactor(0.5, 0.85, -0.25) - 0.4175) > 1e-12;
}
