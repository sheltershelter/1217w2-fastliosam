#include "grid_cost_map/rear_history_review.h"

#include <algorithm>
#include <cmath>

namespace temporal_obstacle
{
namespace
{
using Point = tf2::Vector3;
constexpr double ground = -.1225;
constexpr int64_t second = 1000000000LL;
constexpr int64_t max_gap = second / 5;
constexpr size_t max_sources = 256, max_points = 500000, per_source = 65536;
const Point origin(-.003, 0, .5525);  // Fairy in veh, single-lidar W2 only
Cell key(double x, double y)
{
  return {int(std::floor(x/.30)), int(std::floor(y/.30))};
}

double gap(const tf2::Transform & pose, const Point & center, const Point & point)
{
  // Invert the planar part of the tilted footprint and use its smaller
  // singular value as a conservative distance scale.
  const auto & m = pose.getBasis();
  const double det = m[2][2];
  if (!(det >= .98)) return 0;
  const auto d = point - center;
  const double x = (d.x()*m[1][1] - d.y()*m[0][1])/det;
  const double y = (d.y()*m[0][0] - d.x()*m[1][0])/det;
  return det * std::hypot(std::max(0.,std::abs(x)-.15),std::max(0.,std::abs(y)-.15));
}
}  // namespace

bool RearHistoryReview::Frame::through(const Point & target) const
{
  const auto ray = pose.invXform(target) - origin;
  const double len = ray.length();
  if (!(len >= .30)) return false;
  Point distinct[3];
  unsigned n = 0;
  for (const auto & p : rays) {
    if (p.x() >= 0) continue;
    const auto d = p-origin;
    const double r = d.length();
    if (!(r > len+.30)) continue;
    const auto u = d/r;
    if ((u*len-ray).length2() > .03*.03) continue;
    bool duplicate = false;
    for (unsigned i=0; i<n; ++i)
      if ((u-distinct[i]).length2() <= 3e-10) duplicate = true;
    if (!duplicate) distinct[n++] = u;
    if (n == 3) return true;
  }
  return false;
}

bool RearHistoryReview::Frame::conflict(const Point & world) const
{
  const auto a = pose.invXform(world);
  for (const auto & p : rays) {
    const auto d = p-a;
    if (d.x()*d.x()+d.y()*d.y() <= .01) return true;
  }
  return false;
}

void RearHistoryReview::interrupt()
{
  runs_.clear();
  frames_.clear();
  for (auto & p : sources_) p.second.witnesses.clear();
}

void RearHistoryReview::clear()
{
  sources_.clear();
  count_ = 0;
  interrupt();
}

void RearHistoryReview::scan(int64_t now, const tf2::Transform & pose,
    const std::vector<Point> & returns, const std::vector<Hard> & hard,
    const ObstacleMemory & memory, bool trusted)
{
  queries_ = 0;
  if (!trusted || (!frames_.empty() && (now<=frames_.back().stamp ||
      now-frames_.back().stamp>max_gap))) interrupt();

  // Eviction loses the ability to grant an exception. Never rebuild a source
  // from a suffix of the real obstacle history.
  for (auto it=sources_.begin(); it!=sources_.end();) {
    auto & s = it->second;
    const auto * e = memory.find(it->first);
    if (!e || e->first_hit!=s.first || !s.valid || now-s.last>120*second) {
      count_ -= s.hits.size();
      it = sources_.erase(it);
    } else ++it;
  }
  auto find_source = [&](Cell k) -> Source * {
    auto it = sources_.find(k);
    if (it!=sources_.end()) return &it->second;
    if (sources_.size()>=max_sources || count_>=max_points) return nullptr;
    const auto * e = memory.find(k);
    if (!e || e->first_hit!=now) return nullptr;
    auto & s = sources_[k];
    s.first = now;
    return &s;
  };
  // A hard observation belongs both to its local source square and to
  // the world cell of that square's center. Keep the union without duplicates.
  std::map<Cell,std::pair<Cell,unsigned>> local;
  for (const auto & h : hard) {
    auto * s = find_source(h.key);
    if (!s) continue;
    if (h.x>=0 || h.x< -3 || std::abs(h.y)>2.5) { s->valid=false; continue; }
    local[key(h.x,h.y)] = {h.key,0};
    if (s->hard!=now) ++s->scans;
    s->hard = now;
  }
  for (const auto & p : returns) {
    if (p.x()< -3 || p.x()>8 || std::abs(p.y())>2.5) continue;
    const auto proj = pose * Point(p.x(),p.y(),ground);
    auto add = [&](Cell k) {
      auto * s = find_source(k);
      if (!s || !s->valid) return;
      if (p.z()-ground < .30 || p.x()>=0 || s->hits.size()>=per_source || count_>=max_points) {
        s->valid=false;
        return;
      }
      if (s->last!=now) {
        s->prepared=false;
        s->witnesses.clear();
        s->last=now;
      }
      s->hits.push_back({pose*p,proj,p.z()-ground});
      ++count_;
    };
    const auto k = key(proj.x(),proj.y());
    add(k);
    auto h = local.find(key(p.x(),p.y()));
    if (h!=local.end()) {
      ++h->second.second;
      if (h->second.first!=k) add(h->second.first);
    }
  }
  for (const auto & h : local)
    if (h.second.second<3) sources_.at(h.second.first).valid=false;
  if (!trusted) return;
  if (frames_.size()==5) frames_.pop_front();
  frames_.push_back({now,pose,returns});
  const auto & f = frames_.back();
  for (auto & item : sources_) {
    auto & s = item.second;
    for (auto & pair : s.witnesses) {
      auto & w = pair.second;
      const auto & target = s.hits[pair.first].world;
      if (f.conflict(target)) w.consecutive=0;
      else if (w.consecutive<3) w.consecutive=f.through(target) ? w.consecutive+1 : 0;
      w.stamp=now;
    }
  }
}

bool RearHistoryReview::prepare(Source & s)
{
  if (s.prepared) return true;
  if (s.scans<3 || s.hits.size()<3) return false;
  std::vector<double> heights;
  heights.reserve(s.hits.size());
  for (const auto & p : s.hits) heights.push_back(p.height);
  std::sort(heights.begin(),heights.end());
  double quartile[3];
  for (unsigned k=0;k<3;++k) {
    const double pos=(k+1)*.25*(heights.size()-1);
    const auto i=size_t(pos);
    quartile[k]=heights[i]+(pos-i)*(heights[i+1]-heights[i]);
    double best=1e9;
    for (const auto & p : s.hits) {
      const double d=std::abs(p.height-quartile[k]);
      if (d<best) { best=d; s.anchors[k]=p.world; }
    }
  }
  if (quartile[2]-quartile[0]<.20) { s.valid=false; return false; }
  s.prepared=true;
  return true;
}

bool RearHistoryReview::retainPrior(double x, double y, Cell center, Cell source, const Entry & e)
{
  if (x>=0 || center==source || frames_.size()!=5 || !e.hard || e.obstacle.last!=e.blocked ||
      !e.obstacle.confirmed || e.obstacle.uncertain || ++queries_>16) return false;
  auto it=sources_.find(source);
  if (it==sources_.end()) return false;
  auto & s=it->second;
  const auto & f=frames_.back();
  const auto now=f.stamp;
  if (!s.valid || s.first!=e.first_hit || s.hard!=e.hard || s.last!=e.blocked ||
      now<=s.last || !prepare(s)) return false;
  const Point c=f.pose*Point(x,y,ground);
  std::vector<size_t> edges;
  for (size_t i=0;i<s.hits.size();++i) {
    const auto & h=s.hits[i];
    const double d=std::min(gap(f.pose,c,h.world),gap(f.pose,c,h.projected));
    if (!(d>.03)) return false;
    if (d<=.10) {
      if (edges.size()==2) return false;
      edges.push_back(i);
    }
  }
  // Track only observed boundary points, starting before the 15 s hold
  // ends. Not having a witness always requires current evidence.
  bool earlier=true;
  for (auto i : edges) {
    if (!s.witnesses.count(i) && s.witnesses.size()<8) s.witnesses.emplace(i,Witness{});
    const auto w=s.witnesses.find(i);
    earlier &= w!=s.witnesses.end() && w->second.stamp==now && w->second.consecutive>=3;
  }
  if (now-s.last<15*second) return false;

  unsigned body_votes=0, edge_votes=0;
  for (const auto & frame : frames_) {
    for (const auto & p : frame.rays) {
      const auto q=frame.pose*Point(p.x(),p.y(),ground);
      if (std::abs(q.x()-c.x())<.35 && std::abs(q.y()-c.y())<.35 &&
          gap(f.pose,c,q)<=.10) return false;
    }
    const bool body=std::all_of(s.anchors.begin(),s.anchors.end(),
        [&](const Point & p){return frame.through(p);});
    const bool edge=earlier || std::all_of(edges.begin(),edges.end(),
        [&](size_t i){return frame.through(s.hits[i].world);});
    if (frame.stamp==now && (!body || !edge)) return false;
    body_votes+=body;
    edge_votes+=edge;
  }
  if (body_votes<3 || edge_votes<3) return false;
  auto & run=runs_[key(x,y)];
  auto & votes=run.votes;
  if (!votes.empty() && (votes.back().first!=frames_[3].stamp || run.center!=center ||
      run.source!=source || run.last_hit!=s.last || (votes.front().second-c).length()>.03)) votes.clear();
  run.center=center;
  run.source=source;
  run.last_hit=s.last;
  votes.emplace_back(now,c);
  if (votes.size()>5) votes.pop_front();
  const auto span=now-votes.front().first;
  return votes.size()==5 && span>=350000000LL && span<=550000000LL;
}
}  // namespace temporal_obstacle
