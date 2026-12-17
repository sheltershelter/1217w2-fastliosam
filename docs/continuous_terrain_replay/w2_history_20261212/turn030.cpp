// Standalone offline driver. Input is one row per scan and map variant.
#include "lattice_planner/alignment_probe.hpp"
#include <iostream>

int main()
{
    double x, y, theta, delta;
    float ox, oy, res;
    std::vector<std::int8_t> grid(10000);
    while (std::cin >> x >> y >> theta >> delta >> ox >> oy >> res) {
        for (auto & cell : grid) {
            int cost;
            if (!(std::cin >> cost) || cost < -1 || cost > 100) return 2;
            cell = cost;
        }
        const auto probe = scout_hardware::probeAlignment030(grid,100,100,ox,oy,res,x,y,theta,delta);
        const bool full = scout_hardware::knownClearDisk(grid,100,100,ox,oy,res,x,y,.905,50);
        scout_hardware::AlignmentProbe checked;
        scout_hardware::SweepDiagnostics outer;
        const bool guarded = scout_hardware::alignmentClear(grid,100,100,ox,oy,res,x,y,
            static_cast<float>(theta), static_cast<float>(delta), .905, true, outer, checked);
        const bool half_metre = scout_hardware::alignmentClear(grid,100,100,ox,oy,res,x,y,
            static_cast<float>(theta), static_cast<float>(delta), .905, true, outer, checked, .50);
        std::cout << full << ' ' << probe.center_clear << ' ' << probe.body_clear << ' ' << guarded << ' ' << half_metre << '\n';
    }
    return 0;
}
