#pragma once

#include "grid_cost_map/obstacle_memory.h"
#include <tf2/LinearMath/Transform.h>
#include <array>
#include <deque>

namespace temporal_obstacle
{
// Only a neighbor veto may be set aside. Neither ground nor obstacle memory is edited.
class RearHistoryReview
{
public:
  using Point = tf2::Vector3;
  struct Hard { Cell key; double x, y; };
  void clear();
  void scan(int64_t stamp, const tf2::Transform & pose, const std::vector<Point> & returns,
            const std::vector<Hard> & hard, const ObstacleMemory & memory, bool trusted);
  bool retainPrior(double x, double y, Cell center, Cell source, const Entry & entry);

private:
  struct Echo { Point world, projected; double height; };
  struct Witness { int64_t stamp = 0; unsigned consecutive = 0; };
  struct Source {
    int64_t first = 0, last = 0, hard = 0;
    unsigned scans = 0;
    std::vector<Echo> hits;
    std::array<Point,3> anchors;
    std::map<size_t,Witness> witnesses;
    bool prepared = false, valid = true;
  };
  struct Frame {
    int64_t stamp;
    tf2::Transform pose;
    std::vector<Point> rays;
    bool through(const Point & world) const;
    bool conflict(const Point & world) const;
  };
  struct Run {
    Cell center, source;
    int64_t last_hit;
    std::deque<std::pair<int64_t,Point>> votes;
  };
  void interrupt();
  bool prepare(Source & s);
  std::map<Cell,Source> sources_;
  std::deque<Frame> frames_;
  std::map<Cell,Run> runs_;
  size_t count_ = 0;
  unsigned queries_ = 0;
};
}  // namespace temporal_obstacle
