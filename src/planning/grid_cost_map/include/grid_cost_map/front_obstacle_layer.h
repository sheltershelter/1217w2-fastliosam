#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace front_obstacle
{
constexpr std::array<float, 6> stations{{0.85f, 1.20f, 1.55f, 1.90f, 2.25f, 2.45f}};
using Ground = std::array<float, stations.size()>;

template<std::size_t N>
std::array<float, N> estimateGround(std::array<std::vector<float>, N> & samples)
{
  std::array<float, N> ground;
  ground.fill(std::numeric_limits<float>::quiet_NaN());
  for (std::size_t i = 0; i < N; ++i) {
    auto & values = samples[i];
    if (values.size() < 15) continue;
    const auto mid = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), mid, values.end());
    ground[i] = values.size() % 2 ? *mid : (*mid + *std::max_element(values.begin(), mid)) * 0.5f;
  }
  return ground;
}

struct Return
{
  float x, y, z;
};

inline std::vector<Return> detect(const Ground & ground, const std::vector<Return> & returns)
{
  std::array<std::vector<Return>, stations.size()> clusters;
  for (const auto & p : returns) {
    if (!(p.x >= 0.65f && p.x <= 2.45f && std::abs(p.y) <= 0.32f)) continue;
    for (std::size_t i = 0; i < stations.size(); ++i) {
      const float height = p.z - ground[i];
      if (std::abs(p.x - stations[i]) < 0.21f && height > 0.12f && height < 0.72f) {
        clusters[i].push_back(p);
      }
    }
  }
  std::vector<Return> obstacles;
  for (const auto & cluster : clusters) {
    if (cluster.size() >= 12) obstacles.insert(obstacles.end(), cluster.begin(), cluster.end());
  }
  return obstacles;
}

// The leading edge of the navigation vehicle body is at x = 0.348 m.
constexpr float front_min_x = 0.35f;
constexpr float front_max_x = 4.50f;
constexpr float front_half_width = 1.20f;
constexpr std::array<float, 12> ground_stations{{
  0.50f, 0.85f, 1.20f, 1.55f, 1.90f, 2.25f, 2.60f, 2.95f, 3.30f, 3.65f, 4.00f, 4.35f}};
using GroundProfile = std::array<float, ground_stations.size()>;
using GroundSamples = std::array<std::vector<float>, ground_stations.size()>;

inline void addGroundSample(GroundSamples & samples, Return p, float nominal_ground)
{
  if (!(p.x >= 0.4f && p.x <= 5.45f && std::abs(p.y) <= 1.45f &&
        p.z >= nominal_ground - 0.16f && p.z <= nominal_ground + 0.15f)) return;
  for (std::size_t i = 0; i < ground_stations.size(); ++i) {
    if (std::abs(p.x - ground_stations[i]) < 1.1f) samples[i].push_back(p.z);
  }
}

inline float nearbyGround(const GroundProfile & profile, float x)
{
  // An obstacle can occlude the ground immediately behind it. Use a nearby
  // measured station and bound how far the height can be carried forward.
  float best_distance = 0.90f;
  float height = std::numeric_limits<float>::quiet_NaN();
  for (std::size_t i = 0; i < profile.size(); ++i) {
    const float distance = std::abs(x - ground_stations[i]);
    if (distance < best_distance && std::isfinite(profile[i])) {
      best_distance = distance;
      height = profile[i];
    }
  }
  return height;
}

inline std::vector<Return> detectSupported(const GroundProfile & ground,
                                           const std::vector<Return> & returns)
{
  // Count spatially neighbouring returns so separate speckles across the
  // wider field cannot supply the evidence for each other.
  constexpr float bin_size = 0.25f;
  constexpr int columns = static_cast<int>(front_max_x / bin_size) + 1;
  constexpr int rows = static_cast<int>(2 * front_half_width / bin_size) + 1;
  std::array<std::array<std::vector<Return>, columns>, rows> bins;
  for (const auto & p : returns) {
    if (!(p.x >= front_min_x && p.x <= front_max_x && std::abs(p.y) <= front_half_width)) continue;
    const float height = p.z - nearbyGround(ground, p.x);
    if (!(height > 0.12f && height < 0.72f)) continue;
    const int x = static_cast<int>(p.x / bin_size);
    const int y = static_cast<int>((p.y + front_half_width) / bin_size);
    bins[y][x].push_back(p);
  }

  std::vector<Return> obstacles;
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < columns; ++x) {
      const auto & bin = bins[y][x];
      if (bin.size() < 3) continue;
      std::size_t nearby_returns = 0;
      for (int i = std::max(0, y - 1); i <= std::min(rows - 1, y + 1); ++i) {
        for (int j = std::max(0, x - 1); j <= std::min(columns - 1, x + 1); ++j) {
          nearby_returns += bins[i][j].size();
        }
      }
      if (nearby_returns >= 12) obstacles.insert(obstacles.end(), bin.begin(), bin.end());
    }
  }
  return obstacles;
}
}  // namespace front_obstacle
