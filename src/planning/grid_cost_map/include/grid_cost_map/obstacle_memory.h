#pragma once

#include "grid_cost_map/temporal_obstacle_review.h"
#include <map>
#include <set>
#include <vector>

namespace temporal_obstacle
{
using Cell = std::pair<int, int>;
using Cells = std::set<Cell>;

struct Entry
{
  History obstacle;
  int64_t blocked = 0, hard = 0, first_hit = 0;
  int64_t departed = 0;
};

struct GroundObservation
{
  unsigned points;
  double min_z, max_z;
  bool low_cost;
};
using Ground = std::map<Cell, GroundObservation>;

struct GroundVote
{
  int64_t stamp;
  uint64_t frame;
  GroundObservation observation;
};

struct Update
{
  size_t moving = 0, early = 0, reobserved = 0, sparse = 0;
};

// World-frame occupancy and short tracks are separate from the terrain estimator.
// An unresolved location survives track loss. Only measured ground can close it.
class ObstacleMemory
{
public:
  void clear();
  void interrupt();
  void expireLegacy(int64_t oldest);
  Entry * hit(Cell cell, int64_t stamp, bool hard, bool bounded);
  const Entry * find(Cell cell) const;
  size_t size() const { return entries_.size(); }
  bool overflow() const { return overflow_; }
  Update advance(int64_t stamp, double resolution, const Cells & occupied,
                 const Ground & ground, bool reliable, int64_t hard_ns, double max_relief);

private:
  struct Sample
  {
    int64_t stamp;
    double x, y;
    std::vector<Cell> cells;
  };
  using Track = std::vector<Sample>;
  static std::vector<Sample> components(int64_t stamp, double res, Cells cells);
  static bool moving(const Track & track);
  std::vector<Track> tracks_;
  int64_t last_stamp_ = 0, chain_start_ = 0;
  std::map<Cell, Entry> entries_;
  // Only locations under active review need a short sampling window.
  uint64_t frame_ = 0;
  std::map<Cell, std::vector<GroundVote>> windows_;
  bool overflow_ = false;
};
}  // namespace temporal_obstacle
