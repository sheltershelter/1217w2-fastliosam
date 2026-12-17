#include "grid_cost_map/obstacle_memory.h"

namespace temporal_obstacle
{
namespace
{
constexpr int64_t second = 1000000000LL;
constexpr int64_t max_gap = second / 4;
constexpr int64_t track_span = 12 * second / 10;
constexpr int64_t unclassified_hold = 15 * second;
// At W2's recorded 10 Hz, six scans span about 0.50 s.
constexpr int64_t min_span = 350000000LL;
constexpr int64_t max_span = 550000000LL;
constexpr size_t capacity = 100000;

bool nearHit(const Cells & occupied, Cell p)
{
  for (int dx = -1; dx <= 1; ++dx)
    for (int dy = -1; dy <= 1; ++dy)
      if (occupied.count({p.first + dx, p.second + dy})) return true;
  return false;
}
}  // namespace

void ObstacleMemory::clear()
{
  entries_.clear();
  overflow_ = false;
  interrupt();
}

void ObstacleMemory::interrupt()
{
  tracks_.clear();
  last_stamp_ = 0;
  windows_.clear();
  frame_ = 0;
}

void ObstacleMemory::expireLegacy(int64_t oldest)
{
  for (auto it = entries_.begin(); it != entries_.end();)
    if (it->second.blocked < oldest) it = entries_.erase(it);
    else ++it;
}

const Entry * ObstacleMemory::find(Cell cell) const
{
  auto it = entries_.find(cell);
  return it == entries_.end() ? nullptr : &it->second;
}

Entry * ObstacleMemory::hit(Cell cell, int64_t stamp, bool hard, bool bounded)
{
  if (bounded && entries_.size() >= capacity && !entries_.count(cell)) {
    overflow_ = true;  // Never evict unresolved cells to make room for new ones.
    return nullptr;
  }
  auto & e = entries_[cell];
  if (!e.first_hit) e.first_hit = stamp;
  e.blocked = stamp;
  if (hard) e.hard = stamp;
  e.departed = 0;
  windows_.erase(cell);
  return &e;
}

std::vector<ObstacleMemory::Sample> ObstacleMemory::components(
    int64_t stamp, double res, Cells cells)
{
  std::vector<Sample> result;
  while (!cells.empty()) {
    Sample s{stamp, 0, 0, {*cells.begin()}};
    cells.erase(cells.begin());
    for (size_t i = 0; i < s.cells.size(); ++i) {
      const Cell p = s.cells[i];
      s.x += (p.first + .5) * res;
      s.y += (p.second + .5) * res;
      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy) {
          const Cell q{p.first + dx, p.second + dy};
          if (cells.erase(q)) s.cells.push_back(q);
        }
    }
    // Speckles and large structures never qualify for accelerated review.
    if (s.cells.size() < 2 || s.cells.size() > 20) continue;
    s.x /= s.cells.size();
    s.y /= s.cells.size();
    result.push_back(std::move(s));
  }
  return result;
}

bool ObstacleMemory::moving(const Track & track)
{
  if (track.size() < 4 || track.back().stamp - track.front().stamp < 250000000LL) return false;
  const double net = std::hypot(track.back().x - track.front().x, track.back().y - track.front().y);
  if (net < .45) return false;
  double length = 0;
  unsigned steps = 0;
  for (size_t i = 1; i < track.size(); ++i) {
    const double d = std::hypot(track[i].x-track[i-1].x, track[i].y-track[i-1].y);
    length += d;
    if (d > .05) ++steps;
  }
  return steps >= 3 && net >= .8 * length;
}

Update ObstacleMemory::advance(int64_t stamp, double resolution, const Cells & occupied,
                               const Ground & ground, bool reliable, int64_t hard_ns, double max_relief)
{
  Update result;
  if (!reliable || overflow_ || stamp <= last_stamp_) {
    interrupt();
    return result;
  }
  if (stamp - last_stamp_ > max_gap) interrupt();
  if (!last_stamp_) chain_start_ = stamp;
  auto samples = components(stamp, resolution, occupied);
  std::vector<Track> next(samples.size());
  std::vector<size_t> from(samples.size(), tracks_.size()), votes(tracks_.size(), 0);
  // Require a unique match in both directions. Break the chain on splits/merges.
  const double gate = .20 + 2.0 * (stamp - last_stamp_) / second;
  for (size_t i = 0; i < samples.size(); ++i) {
    unsigned candidates = 0;
    for (size_t j = 0; j < tracks_.size(); ++j) {
      const auto & prev = tracks_[j].back();
      if (std::hypot(samples[i].x - prev.x, samples[i].y - prev.y) > gate) continue;
      ++votes[j];
      ++candidates;
      from[i] = j;
    }
    if (candidates != 1) from[i] = tracks_.size();
  }
  for (size_t i = 0; i < samples.size(); ++i) {
    auto & track = next[i];
    if (from[i] < tracks_.size() && votes[from[i]] == 1) {
      const auto n = tracks_[from[i]].back().cells.size(), m = samples[i].cells.size();
      if (std::max(n, m) <= 2 * std::min(n, m)) track = std::move(tracks_[from[i]]);
    }
    track.push_back(std::move(samples[i]));
    while (stamp - track.front().stamp > track_span || track.size() > 24) track.erase(track.begin());
    if (!moving(track)) continue;
    ++result.moving;
    for (const auto & s : track) {
      for (const auto & cell : s.cells) {
        auto it = entries_.find(cell);
        if (it == entries_.end() || it->second.blocked != s.stamp || nearHit(occupied, cell)) continue;
        it->second.departed = stamp;
      }
    }
  }
  tracks_ = std::move(next);
  ++frame_;
  // A hit next door also interrupts confirmation on a scan with no ground.
  for (auto it = windows_.begin(); it != windows_.end();) {
    if (stamp - it->second.back().stamp > max_gap || nearHit(occupied, it->first))
      it = windows_.erase(it);
    else ++it;
  }
  for (const auto & pair : ground) {
    const auto & cell = pair.first;
    auto it = entries_.find(cell);
    if (it == entries_.end() || nearHit(occupied, cell)) continue;
    const auto & e = it->second;
    const auto & z = pair.second;
    const bool early = stamp - e.blocked < unclassified_hold;
    const bool departed = e.departed > e.blocked && e.departed >= chain_start_ &&
        e.departed <= stamp && stamp - e.departed <= 2 * second;
    // A measured conflict is not a missing scan. Never bridge it with old votes.
    if (stamp <= e.blocked || (early && !departed) || !z.low_cost || !z.points ||
        !std::isfinite(z.min_z) || !std::isfinite(z.max_z) || z.max_z < z.min_z ||
        !(z.max_z - z.min_z <= max_relief)) {
      windows_.erase(cell);
      continue;
    }
    auto & votes = windows_[cell];
    while (!votes.empty() && (frame_ - votes.front().frame >= 6 ||
                              stamp - votes.front().stamp > max_span))
      votes.erase(votes.begin());
    votes.push_back({stamp, frame_, z});
    if (votes.size() < 3 || (e.hard && stamp - e.hard <= hard_ns)) continue;
    // Preserve the original three consecutive dense scans. For sparse returns,
    // require five of six scans, with a new observation on the current scan.
    const bool dense = votes[votes.size()-3].frame == frame_ - 2 &&
        std::all_of(votes.end()-3, votes.end(), [](const GroundVote & v) {
          return v.observation.points >= 3;
        });
    if (!dense) {
      if (votes.size() < 5 || stamp - votes.front().stamp < min_span) continue;
      unsigned points = 0;
      double low = z.min_z, high = z.max_z;
      for (const auto & v : votes) {
        points += std::min(3u, v.observation.points);
        low = std::min(low, v.observation.min_z);
        high = std::max(high, v.observation.max_z);
      }
      if (points < 9 || high - low > max_relief) continue;
      ++result.sparse;
    }
    windows_.erase(cell);
    if (early) ++result.early;
    else ++result.reobserved;
    entries_.erase(it);
  }
  last_stamp_ = stamp;
  return result;
}
}  // namespace temporal_obstacle
