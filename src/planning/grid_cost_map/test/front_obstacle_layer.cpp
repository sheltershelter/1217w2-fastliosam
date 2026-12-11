#include "grid_cost_map/front_obstacle_layer.h"

#include <iostream>

int main()
{
  using namespace front_obstacle;
  constexpr float ground_z = -0.1225f;
  GroundSamples samples;
  for (int i = 0; i < 24; ++i) {
    addGroundSample(samples, {2.10f, 0.01f * i, ground_z}, ground_z);
  }
  const auto ground = estimateGround(samples);
  if (std::isfinite(ground[1]) || !std::isfinite(ground[2])) {
    std::cerr << "Fixture must leave the close station without ground while observing its neighbour\n";
    return 1;
  }

  std::vector<Return> points;
  for (int i = 0; i < 12; ++i) {
    // A close obstacle straddles two bins and only its top is visible.
    points.push_back({0.48f + i * 0.004f, 0.23f, 0.43f});
    points.push_back({2.30f + i * 0.005f, 0.82f, 0.35f});
    points.push_back({0.55f, -0.15f, ground_z + 0.075f});
    points.push_back({0.27f, 0.03f, 0.4f});
    points.push_back({0.50f, 0.98f, 0.78f});
    points.push_back({4.40f, 0.0f, 0.45f});
  }
  // Separate speckles must not form a single obstacle across the corridor.
  for (int i = 0; i < 6; ++i) {
    points.push_back({1.60f, -0.80f, 0.35f});
    points.push_back({1.60f, 0.80f, 0.35f});
  }
  const auto obstacles = detectSupported(ground, points);
  const auto close = std::count_if(obstacles.begin(), obstacles.end(), [](Return p) { return p.x < 0.60f; });
  const auto side = std::count_if(obstacles.begin(), obstacles.end(), [](Return p) { return p.x > 2.20f && p.x < 2.40f; });
  if (obstacles.size() != 24 || close != 12 || side != 12) {
    std::cerr << "Expected close and off-centre obstacles only, got " << obstacles.size() << " returns\n";
    return 1;
  }
  return 0;
}
