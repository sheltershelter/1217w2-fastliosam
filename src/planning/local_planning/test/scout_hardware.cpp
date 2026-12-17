#include "lattice_planner/scout_hardware.hpp"
#include "lattice_planner/alignment_probe.hpp"

#include <cmath>
#include <iostream>
#include <random>
#include <utility>

int main()
{
    using namespace scout_hardware;
    bool ok = true;
    const auto check = [&](bool condition, const char * failure) {
        if (!condition) std::cerr << failure << '\n';
        ok &= condition;
    };
    check(stationaryWheel(.10f, -.10) && stationaryWheel(-.10f, .10), "inclusive wheel thresholds");
    check(!stationaryWheel(.1001f, 0) && !stationaryWheel(0, -.1001), "reject wheel motion over limits");
    check(stationaryDisplacement(.10,0) && stationaryDisplacement(.06,.08), "accept 10 cm XY");
    check(!stationaryDisplacement(.1001,0) && !stationaryDisplacement(.08,.08), "reject above 10 cm XY");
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
    check(chassisCoveredByThreeCircles(.348, .290, .18, .18, .34), "fitted circles cover the chassis rectangle");
    check(!chassisCoveredByThreeCircles(.348, .290, .325, .12, .30), "old three circles miss a rear corner");
    FrontOccupiedIndex index;
    constexpr double res = static_cast<double>(0.30f), ox = -14.987, oy = -15.113;
    index.reset(100, 100, ox, oy, res);
    check(!index.intersectsCircle(1., 0., .5), "an empty grid cannot report a hit");
    std::vector<std::pair<double, double>> cells;
    std::mt19937 rng(314159);
    for (int i = 0; i < 80; ++i) {
        const int r = 45 + rng() % 10, c = 51 + rng() % 14;
        const double x = ox + c * res, y = oy + r * res;
        cells.emplace_back(x, y);
        index.addCell(r, c, x, y);
    }
    auto brute = [&](double x, double y, double radius) {
        return std::any_of(cells.begin(), cells.end(), [&](const auto & cell) {
            const double dx = std::max({cell.first - x, x - cell.first - res, 0.0});
            const double dy = std::max({cell.second - y, y - cell.second - res, 0.0});
            return dx * dx + dy * dy < radius * radius;
        });
    };
    std::uniform_real_distribution<double> xy(-5., 8.), rr(.20,.90);
    for (int i = 0; i < 2000; ++i) {
        const auto & cell = cells[i % cells.size()];
        const double radius = rr(rng);
        const double x = i % 2 ? xy(rng) : cell.first + res + radius + (i % 3 - 1) * 1e-12;
        const double y = i % 2 ? xy(rng) : cell.second + res / 2;
        check(index.intersectsCircle(x, y, radius) == brute(x, y, radius), "indexed and brute collision differ");
    }
    index.reset(100, 100, ox, oy, res);
    check(!index.intersectsCircle(2., 0., 2.), "reset must discard occupied cells");
    std::vector<std::int8_t> grid(100, 0);
    const auto sweep = [&] {return knownClearDisk(grid, 10, 10, -1.5, -1.5, .30, 0, 0, .905, 50);};
    check(sweep(), "known clear full sweep");
    grid[5 * 10 + 2] = -1;
    check(!sweep(), "rear unknown blocks a rotation");
    grid[5 * 10 + 2] = 100;
    check(!sweep(), "rear obstacle blocks a rotation");
    grid[5 * 10 + 2] = 0;
    grid[0] = 100;
    check(sweep(), "distant occupied cell does not block the sweep");
    check(!knownClearDisk(grid, 10, 10, -1.5, -1.5, .30, .7, 0, .905, 50), "rotation outside grid is blocked");
    SweepDiagnostics report;
    const auto diagnose = [&] {
        return knownClearDisk(grid, 10, 10, -1.5, -1.5, .30, 0, 0, .905, 50, &report);
    };
    grid[56] = -1;
    grid[66] = 51;
    check(!diagnose() && report.valid && report.unknown == 1 && report.high_cost == 1 &&
          std::abs(report.first_x - .45) < 1e-6 && std::abs(report.first_y - .15) < 1e-6,
          "identify close unknown and high-cost cells separately");
    grid[56] = grid[66] = 50;
    check(diagnose() && !report.unknown && !report.high_cost, "clear previous diagnostic counts");
    for (int cell = 0; cell < 100; ++cell) {
        grid[cell] = -1;
        check(sweep() == diagnose(), "diagnostics cannot alter sweep authorization");
        grid[cell] = 0;
    }
    const auto probe = [&](double turn) {
        return probeAlignment030(grid, 10, 10, -1.5, -1.5, .30, 0, 0, 0, turn);
    };
    check(probe(2.76).body_clear, "unobstructed 0.30 m probe");
    // The diagonal cell begins at (0.30,0.30), outside the center disk.
    for (int value : {-1, 51, 100}) {
        grid[66] = value;
        for (double turn : {1.344, -1.344, 2.76, -2.76}) {
            const auto result = probe(turn);
            check(result.center_clear && !result.body_clear, "single disk misses corner contact");
        }
        grid[66] = 0;
    }
    grid[52] = -1;
    check(probe(1.344).body_clear && !sweep(), "diagnostic does not change full sweep");
    grid[52] = 0;
    check(!probeAlignment030(grid,10,10,-1.5,-1.5,.30,1.1,0,0,1.34).body_clear,
          "outer disk crossing map bounds");
    check(!probe(NAN).body_clear, "invalid rotation");
    const auto authorize = [&](bool enabled, double pivot=0.0) {
        AlignmentProbe body;
        return alignmentClear(grid, 10, 10, -1.5, -1.5, .30, pivot, 0, 0, 1.344,
                              .905, enabled, report, body);
    };
    check(authorize(true) && authorize(false), "open space");
    check(!authorize(true,.051), "drift cannot consume the quadrant coverage margin");
    grid[52] = -1;
    check(authorize(true) && !authorize(false), "only exterior unknown may be skipped");
    for (int value : {51, 100}) {
        grid[52] = value;
        check(!authorize(true), "keep known high costs in original disk");
    }
    grid[52] = 0;
    grid[66] = -1;
    check(!authorize(true), "inner unknown cannot be skipped");
    grid[66] = 0;
    for (int cell = 0; cell < 100; ++cell) {
        grid[cell] = 100;
        check(!authorize(true) || sweep(), "four disks cannot bypass the outer high-cost veto");
        grid[cell] = -1;
        check(authorize(false)==sweep(), "opt-out must retain original check");
        grid[cell] = 0;
    }
    const auto trial = [&](bool four, double guard) {
        AlignmentProbe body;
        return alignmentClear(grid, 10, 10, -1.5, -1.5, .30, 0, 0, 0, 1.344,
                              .905, four, report, body, guard);
    };
    grid[52] = 51; // Near edge 0.60 m from pivot, outside the four disks.
    check(trial(true,.50) && !trial(true,.905), "W2 cost radius is independent");
    check(!trial(false,.50), "single disk mode retains original radius");
    grid[52] = 0;
    grid[66] = 51; // Center 0.636 m away, nearest edge 0.424 m.
    check(!trial(true,.50) && report.high_cost == 1, "test square edges, not centers");
    grid[66] = 0;
    check(!trial(true,.49) && !trial(true,NAN), "invalid radius fails closed");
    const auto displaced = [&](double pivot, double latest, double limit=.50) {
        AlignmentProbe result;
        return alignmentClear(grid,10,10,-1.5,-1.5,.30,pivot,0,0,1.344,
                              .905,true,report,result,.50,limit,latest,0);
    };
    for (double d : {.06, .07301, .11, .35, .50})
        check(displaced(d,0) && displaced(0,-d), "W2 permits checked pivot shifts on clear ground");
    check(!displaced(.501,0) && !displaced(0,-.501) && !displaced(.3,-.3),
          "grid and live displacement are both measured from the original pivot");
    check(!displaced(0,0,NAN) && !displaced(0,0,.501) && !displaced(0,NAN), "invalid drift input");
    for (int value : {-1,51,100}) {
        grid[5*10+7]=value;  // x starts at +0.6, beyond the centered sweep.
        check(displaced(0,0) && !displaced(0,.4) && !displaced(.4,0),
              "retain unknown and obstacle vetoes at both ends");
        grid[5*10+7]=0;
        grid[5*10+3]=value;
        check(!displaced(.5,0), "the shifted pivot cannot hide cells at the grid-time body");
        grid[5*10+3]=0;
    }
    // Binary-exact test grid. Cell starts at (0.5,0.0) on the guard boundary.
    std::vector<std::int8_t> fine(256*256,0);
    AlignmentProbe body;
    const auto fine_trial = [&] {
        return alignmentClear(fine,256,256,-1,-1,1./128.,0,0,0,1.344,.905,true,report,body,.50);
    };
    fine[128*256+192] = 51;
    check(!fine_trial() && report.high_cost == 1, "guard includes boundary contact");
    fine[128*256+192] = 0;
    // A rotating quadrant passes the positive y axis beyond the 0.50 m guard.
    for (int value : {-1,51,100}) {
        fine[193*256+128] = value;
        check(!fine_trial() && report.valid && !report.high_cost && !body.body_clear,
              "full four-disk check protects swept cells beyond the guard");
        const bool allowed = alignmentClear(fine,256,256,-1,-1,1./128.,0,0,0,1.344,
                                             .905,true,report,body,.50,.50,0,0,true);
        check(allowed == (value == -1), "partial mode still checks corners beyond the cost guard");
        check(alignmentClear(fine,256,256,-1,-1,1./128.,0,0,0,1.344,
                             .905,true,report,body,.50,.50,0,0,true,true) == (value == -1),
              "disabling the ratio preserves swept high costs beyond the guard");
    }
    const auto partial = [&](double pivot=0., double live=0., bool four=true) {
        return alignmentClear(grid,10,10,-1.5,-1.5,.30,pivot,0,0,-1.344,
                              .905,four,report,body,.50,.50,live,0,true);
    };
    grid[66] = -1;
    check(partial() && body.touched_unknown && report.unknown == 1 && grid[66] == -1,
          "isolated corner unknown is reported without mutating the map");
    check(!partial(0,0,false) && !displaced(0,0), "legacy and default checks remain strict");
    grid[55] = -1;
    check(!partial() && body.touched_unknown, "excess unknown in a swept disk blocks the turn");
    grid[66] = 0;
    // Avoid near-tangency. A 0.30 m disk centered on a 0.45 m cell covers
    // five cells. At a grid vertex it covers only four.
    const auto center_passes = [&](double origin) {
        return probeAlignment030(grid,10,10,origin,origin,.45,0,0,0,1.344,true).center_clear;
    };
    check(center_passes(-2.475), "one unknown out of five is exactly 20 percent");
    check(!center_passes(-2.25), "one unknown out of four exceeds 20 percent");
    for (int cost : {51,99,100,-2}) {
        grid[66] = cost;
        check(!partial(), "unknown never masks high or malformed costs");
    }
    grid[66] = grid[55] = 0;
    grid[57] = -1;
    check(partial(.4,0) && body.touched_unknown && partial(0,.4) && body.touched_unknown,
          "accept and report partial coverage along both pivot segments");
    check(!partial(.501,0) && !partial(0,-.501), "partial mode retains drift bounds");
    grid[57] = 100;
    check(!partial(.4,0) && !partial(0,.4), "shifted obstacles remain blocking");
    grid[57] = 0;
    check(partial() && !body.touched_unknown, "clear sweep resets unknown diagnostics");
    std::fill(grid.begin(),grid.end(),-1);
    check(!partial(), "an entirely unknown map cannot authorize rotation");
    grid[44] = 0;
    check(!partial(), "one shared known cell cannot authorize a mostly unknown sweep");
    grid.pop_back();
    check(!partial(), "invalid map size fails closed");

    // W2 15:15:45: two rear columns, spanning three rows. Re-evaluate the
    // unmodified occupancy data, including the float32 resolution in the bag.
    std::vector<std::int8_t> rear(10000,30);
    for (int row : {48,49,50})
        for (int col : {48,49}) rear[row*100+col] = -1;
    const auto w2 = [&](bool skip, double live=0., bool partial_enabled=true) {
        return alignmentClear(rear,100,100,-15,-15,.30f,0,0,0,-3.091,.905,true,
                              report,body,.50,.50,live,0,partial_enabled,skip);
    };
    const auto original = rear;
    check(!w2(false) && w2(true) && body.touched_unknown && rear==original,
          "optional W2 ratio bypass accepts six rear unknowns without editing the map");
    check(!w2(true,0,false), "ratio option alone cannot enable partial coverage");
    check(!w2(true,.501), "ratio option retains pivot drift bound");
    for (int value : {51,99,100,-2}) {
        rear[4948] = value;
        check(!w2(true) && report.high_cost, "rear cost or malformed cell still vetoes");
    }
    rear = original;
    rear[5052] = 100;
    check(w2(true) && !w2(true,.4), "check current center after drift even without ratio");
    std::fill(rear.begin(),rear.end(),-1);
    check(!w2(true), "entirely unknown center remains blocked");
    rear[5050] = 0;
    rear.pop_back();
    check(!w2(true), "malformed map remains blocked without ratio");
    std::fill(fine.begin(),fine.end(),-1);
    fine[128*256+160] = 0;
    check(!alignmentClear(fine,256,256,-1,-1,1./128.,0,0,0,1.344,
                          .905,true,report,body,.50,.50,0,0,true,true) && body.center_clear,
          "an entirely unknown quadrant remains blocked even with a known center disk");
    return ok ? 0 : 1;
}
