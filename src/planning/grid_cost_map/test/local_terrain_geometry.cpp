#include "grid_cost_map/local_terrain_geometry.h"

#include <cstdlib>
#include <iostream>

namespace
{
constexpr double ground = -0.1225;
constexpr double dx = 0.3;

void require(bool okay, const char * message)
{
  if (!okay) {
    std::cerr << message << '\n';
    std::exit(1);
  }
}

bool near(double a, double b) { return std::abs(a - b) < 1e-5; }

grid_map::GridMap fixture()
{
  grid_map::GridMap map({"elevation_low", "elevation"});
  map.setGeometry(grid_map::Length(8 * dx, 12 * dx), dx);
  return map;
}

void set(grid_map::GridMap & map, int x, int y, double z)
{
  const grid_map::Position p((x + 0.5) * dx, (y + 0.5) * dx);
  map.atPosition("elevation_low", p) = z;
  map.atPosition("elevation", p) = 0.0;
}

double get(const grid_map::GridMap & map, const char * layer, int x, int y)
{
  return map.atPosition(layer, {(x + 0.5) * dx, (y + 0.5) * dx});
}
}

int main()
{
  const local_terrain::GeometryParams params;
  std::vector<std::uint8_t> consistent_neighbors;
  const auto measure = [&](grid_map::GridMap & map) {
    local_terrain::computeLocalTerrainGeometry(map, params, &consistent_neighbors);
  };
  const auto support = [&](const grid_map::GridMap & map, int x, int y) {
    grid_map::Index index;
    require(map.getIndex({(x + 0.5) * dx, (y + 0.5) * dx}, index), "support query outside fixture");
    return consistent_neighbors.at(static_cast<std::size_t>(index(0)) * map.getSize()(1) + index(1));
  };
  for (const double h : {0.12, 0.16}) {
    auto map = fixture();
    for (int x = -2; x <= 3; ++x)
      for (int y = -2; y <= 2; ++y) set(map, x, y, ground + (x >= 2 ? h : 0.0));
    measure(map);
    require(near(get(map, "terrain_step", 2, 0), h) && near(get(map, "terrain_step", 1, 0), 0.0) &&
        near(get(map, "terrain_step", 3, 0), 0.0), "curb must only mark the entry edge");
    require(get(map, "terrain_roughness", 1, 0) < params.height_dead_m, "curb contaminated approach ground");
  }
  for (const double h : {0.40 - ground, -0.30 - ground, 0.08 - ground}) {
    auto map = fixture();
    for (int x = -2; x <= 3; ++x)
      for (int y = -2; y <= 2; ++y) set(map, x, y, ground);
    set(map, 2, 0, ground + h);
    measure(map);
    require(near(get(map, "terrain_step", 2, 0), std::abs(h)), "missed bollard, pit or rock");
    require(near(get(map, "terrain_step", 1, 0), 0.0), "obstacle marked the approach");
    if (h > 0) require(near(get(map, "terrain_step", 3, 0), 0.0), "isolated rock marked the back edge");
  }
  const double angle = 10.0 * M_PI / 180.0;
  for (bool bank : {false, true}) {
    auto map = fixture();
    for (int x = -3; x <= 3; ++x)
      for (int y = -4; y <= 4; ++y) set(map, x, y, ground + (bank ? y : x) * dx * std::tan(angle));
    measure(map);
    require(near(get(map, "terrain_step", 2, 2), 0.0) &&
        near(get(map, "terrain_roughness", 2, 2), 0.0), "smooth ramp mistaken for a step");
    require(near(get(map, "terrain_normal_x", 2, 2), bank ? 0.0 : -std::sin(angle)) &&
        near(get(map, "terrain_normal_y", 2, 2), bank ? -std::sin(angle) : 0.0) &&
        near(get(map, "terrain_normal_z", 2, 2), std::cos(angle)), "wrong ramp normal");
  }
  auto map = fixture();
  set(map, 2, 2, ground);
  measure(map);
  require(support(map, 2, 2) == 0.0 &&
      std::isnan(get(map, "terrain_normal_z", 2, 2)), "isolated return claimed plane support");
  for (int x = 1; x <= 3; ++x)
    for (int y = 1; y <= 3; ++y) set(map, x, y, ground);
  measure(map);
  require(support(map, 2, 2) >= 3.0, "missing road support");
  map["elevation_low"].setConstant(NAN);
  measure(map);
  require(std::isnan(get(map, "terrain_normal_z", 2, 2)), "previous scan plane survived reset");

  double mean = 0.0, var = 0.0;
  int count = 0;
  local_terrain::kalmanUpdateElevation(mean, var, count, ground, 0.01, 0.0);
  local_terrain::kalmanUpdateElevation(mean, var, count, ground + 0.002, 0.01, 0.1);
  const auto cost = [&]() { return local_terrain::kalmanTemporalCost(var, 0.1, 20, 0.025, 0.06, 0.15); };
  require(count == 2 && near(cost(), 0.20), "stable Kalman estimate must retain baseline cost");
  local_terrain::kalmanUpdateElevation(mean, var, count, ground + 0.15, 0.01, 0.1);
  require(cost() > 0.40 && cost() <= 0.98, "Kalman inconsistency must increase soft cost");

  std::vector<std::uint8_t> lethal_mask(100, 0);
  std::vector<int> elevated(100, 0);
  const auto mark = [&](int r, int c, int points) {
    lethal_mask[r * 10 + c] = 1;
    elevated[r * 10 + c] = points;
  };
  mark(1, 1, 3);
  mark(1, 5, 1);
  mark(2, 6, 2);
  mark(5, 1, 2);
  mark(5, 2, 2);
  mark(6, 1, 1);
  mark(8, 8, 8);
  std::size_t demoted_cells = 0, demoted_components = 0;
  const auto filter = [&](int cells, int points) {
    return local_terrain::filterGlobalLethalComponents(
        10, 10, lethal_mask, elevated, cells, points, &demoted_cells, &demoted_components);
  };
  const auto confirmed = filter(3, 4);
  require(!confirmed[11], "sparse single-cell ghost remained hard");
  require(!confirmed[15] && !confirmed[26], "sparse diagonal ghost remained hard");
  require(confirmed[51] && confirmed[52] && confirmed[61], "supported bollard lost hard cells");
  require(confirmed[88], "dense single-cell pole lost its hard cell");
  require(demoted_cells == 3 && demoted_components == 2, "wrong sparse component counts");
  require(filter(0, 0) == lethal_mask && demoted_cells == 0 && demoted_components == 0,
      "disabled global filter changed the lethal mask");
}
