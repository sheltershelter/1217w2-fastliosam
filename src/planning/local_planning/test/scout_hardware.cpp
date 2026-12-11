#include "lattice_planner/scout_hardware.hpp"

#include <cmath>
#include <iostream>

int main()
{
    using namespace scout_hardware;
    bool ok = true;
    const auto check = [&](bool condition, const char * failure) {
        if (!condition) std::cerr << failure << '\n';
        ok &= condition;
    };
    const auto old = passCorridor(false, true, .30, .325, .12, .30);
    const auto fit = passCorridor(true, true, .30, .325, .12, .30);
    check(std::abs(old.half_width - 1.20) < 1e-12 && std::abs(old.rear_edge + .625) < 1e-12,
          "legacy corridor must remain unchanged");
    check(cellOverlapsPassCorridor(-.9, 0., .3, old, 3.) &&
          !cellOverlapsPassCorridor(-.9, 0., .3, fit, 3.), "entirely behind fitted rear edge");
    check(cellOverlapsPassCorridor(1.2, .9, .3, old, 3.) &&
          !cellOverlapsPassCorridor(1.2, .9, .3, fit, 3.), "far lateral hard cell");
    check(cellOverlapsPassCorridor(-.60, -.30, .30, fit, 3.) &&
          cellOverlapsPassCorridor(1., .45, .30, fit, 3.) &&
          cellOverlapsPassCorridor(1., -.75, .30, fit, 3.) &&
          cellOverlapsPassCorridor(1., 0., .30, fit, 3.), "keep overlapping rear, side and front cells");
    check(!cellOverlapsPassCorridor(3.1, 0., .30, fit, 3.), "forward soft corridor bounded");
    return ok ? 0 : 1;
}
