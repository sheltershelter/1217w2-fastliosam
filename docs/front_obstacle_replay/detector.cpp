#include "grid_cost_map/front_obstacle_layer.h"

#include <cstddef>

using front_obstacle::Return;

// Same fixed-zone filters as BuildCostMap::FrontGroundCallback/FindFrontObstacleCells.
// Only extra regions and their stations belong to this offline experiment.
constexpr std::array<float, 7> extra_stations{{0.34f, 0.60f, 2.70f, 3.05f, 3.40f, 3.75f, 4.05f}};

template<std::size_t N>
auto groundSamples(const std::array<float, N> & stations, const Return * raw,
                   std::size_t n, double ground_z, double xmax)
{
  std::array<std::vector<float>, N> samples;
  for (std::size_t p = 0; p < n; ++p) {
    const auto & point = raw[p];
    if (!(point.x >= 0.4 && point.x <= xmax && std::abs(point.y) <= 1.45 &&
          point.z >= ground_z - 0.16 && point.z <= ground_z + 0.15)) continue;
    for (std::size_t i = 0; i < N; ++i) {
      if (std::abs(double(point.x) - stations[i]) < 1.1) samples[i].push_back(point.z);
    }
  }
  return samples;
}

struct SweepPose { double x, y, cosine, sine; };

extern "C" void detect_zones(
    const Return * raw, std::size_t n_raw, const Return * scan, std::size_t n_scan,
    double ground_z, double speed, double yaw_rate, unsigned char * labels)
{
  auto fixed_samples = groundSamples(front_obstacle::stations, raw, n_raw, ground_z, 4.5);
  const auto fixed_ground = front_obstacle::estimateGround(fixed_samples);
  const auto fixed = front_obstacle::detect(fixed_ground, std::vector<Return>(scan, scan + n_scan));
  const double v = std::clamp(speed, 0.0, 2.0);
  const double xmax = 2.45 + 0.8 * v;
  std::vector<SweepPose> sweep;
  if (std::abs(yaw_rate) >= 0.10) {
    for (int step = 1; step <= 20; ++step) {
      const auto a = yaw_rate * (step * 0.1);
      sweep.push_back({v / yaw_rate * std::sin(a), v / yaw_rate * (1 - std::cos(a)),
                       std::cos(a), std::sin(a)});
    }
  }

  auto additional_ground = groundSamples(front_obstacle::stations, raw, n_raw, ground_z, 5.2);
  auto extra_ground = groundSamples(extra_stations, raw, n_raw, ground_z, 5.2);
  std::vector<std::size_t> extension, turn;
  for (std::size_t i = 0; i < n_scan; ++i) {
    const auto & p = scan[i];
    const bool in_fixed = p.x >= 0.65f && p.x <= 2.45f && std::abs(p.y) <= 0.32f;
    if (in_fixed) {
      if (std::any_of(fixed.begin(), fixed.end(), [&](const auto & q) {
            return p.x == q.x && p.y == q.y && p.z == q.z;
          })) labels[i] |= 1;
      continue;
    }
    if (p.x >= 0.65f && p.x <= xmax && std::abs(p.y) <= 0.32f) {
      extension.push_back(i);
      continue;
    }
    // Bounds and current-body exclusion from the Nov 29 experimental script.
    if (p.x < 0.24f || p.x > 4.2f || std::abs(p.y) > 2.25f ||
        (p.x <= 0.348f && std::abs(p.y) <= 0.29f)) continue;
    for (const auto & pos : sweep) {
      const auto dx = p.x - pos.x;
      const auto dy = p.y - pos.y;
      if (std::abs(pos.cosine * dx + pos.sine * dy) <= 0.448 &&
          std::abs(-pos.sine * dx + pos.cosine * dy) <= 0.39) {
        turn.push_back(i);
        break;
      }
    }
  }
  const auto vote = [&](const auto & stations, auto & samples) {
    for (std::size_t station = 0; station < stations.size(); ++station) {
      auto & z = samples[station];
      if (z.size() < 15) continue;
      const auto mid = z.begin() + z.size() / 2;
      std::nth_element(z.begin(), mid, z.end());
      const float ground = z.size() % 2 ? *mid : (*mid + *std::max_element(z.begin(), mid)) * 0.5f;
      const auto mark = [&](const auto & candidates, unsigned char flag) {
        std::vector<std::size_t> cluster;
        for (auto i : candidates) {
          const auto & p = scan[i];
          const auto height = p.z - ground;
          if (std::abs(p.x - stations[station]) < 0.21f && height > 0.12f && height < 0.72f)
            cluster.push_back(i);
        }
        if (cluster.size() >= 12)
          for (auto i : cluster) labels[i] |= flag;
      };
      mark(extension, 2);
      mark(turn, 4);
    }
  };
  vote(front_obstacle::stations, additional_ground);
  vote(extra_stations, extra_ground);
}
