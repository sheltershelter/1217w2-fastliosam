#include "lattice_planner/alignment_probe.hpp"
#include <iostream>

int main() {
    double x, y, vx, vy, heading, turn, ox, oy, res;
    std::vector<std::int8_t> cells(10000);
    while (std::cin >> x >> y >> vx >> vy >> heading >> turn >> ox >> oy >> res) {
        for (auto & cell : cells) {
            int cost;
            if (!(std::cin >> cost) || cost < -1 || cost > 100) return 1;
            cell = cost;
        }
        for (double limit : {.05, .50}) {
            scout_hardware::SweepDiagnostics outer;
            scout_hardware::AlignmentProbe probe;
            std::cout << scout_hardware::alignmentClear(cells,100,100,ox,oy,res,x,y,
                heading,turn,.905,true,outer,probe,.50,limit,vx,vy) << ' ';
        }
        std::cout << '\n';
    }
}
