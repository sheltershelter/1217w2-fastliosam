#pragma once
#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace mapping {
// Offline visibility voting on the final, graph-corrected keyframes.
class DynamicFilter {
    struct Key {
        int x, y, z;
        bool operator==(const Key &b) const { return x==b.x && y==b.y && z==b.z; }
    };
    struct Hash {
        size_t operator()(const Key &p) const {
            return (p.x*73856093u) ^ (p.y*19349663u) ^ (p.z*83492791u);
        }
    };
    struct Cell {
        int hits=0, free_views=0, last_hit=-1, last_free=-1;
        bool transient=false;
    };
    static constexpr float width=0.20f;
    static Key key(const Eigen::Vector3f &v) {
        return {int(std::floor(v.x()/width)), int(std::floor(v.y()/width)), int(std::floor(v.z()/width))};
    }
    // Protect edges of repeatedly visible surfaces. Only consider face
    // neighbours so that a nearby wall does not protect a passing person.
    bool nextToSurface(const Key &k) const {
        constexpr Key offsets[]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        for (const auto &d:offsets) {
            const auto it=cells.find({k.x+d.x,k.y+d.y,k.z+d.z});
            if (it==cells.end()) continue;
            const auto &adjacent=it->second;
            if (adjacent.hits>=4 && adjacent.hits>adjacent.free_views) return true;
        }
        return false;
    }
    using Cloud=pcl::PointCloud<pcl::PointXYZI>;
    std::unordered_map<Key,Cell,Hash> cells;
    std::vector<std::pair<size_t,Eigen::Vector3f>> frames;
public:
    void addFrame(size_t end, const Eigen::Vector3f &sensor) {
        frames.emplace_back(end,sensor);
    }
    void split(const Cloud &input, Cloud &kept, Cloud &removed) {
        for (const auto &p:input)
            if (p.getVector3fMap().allFinite()) cells.try_emplace(key(p.getVector3fMap()));
        size_t begin=0;
        for (int i=0; i<int(frames.size()); ++i) {
            const auto &[end,origin]=frames[i];
            // Endpoint wins over any crossing ray from the same scan.
            for (size_t j=begin; j<end; ++j) {
                const Eigen::Vector3f p=input[j].getVector3fMap();
                if (!p.allFinite()) continue;
                auto &c=cells.at(key(p));
                if (c.last_hit!=i) { c.last_hit=i; ++c.hits; }
            }
            for (size_t j=begin; j<end; ++j) {
                const Eigen::Vector3f ray=input[j].getVector3fMap()-origin;
                const float range=ray.norm();
                if (!std::isfinite(range) || range<1.0f) continue;
                const Eigen::Vector3f direction=ray/range;
                // Stop short of the measured surface. Missing returns cast no votes.
                const float limit=std::min(25.f,range-0.4f);
                for (float d=0.6f; d<limit; d+=width*0.6f) {
                    auto it=cells.find(key(origin+d*direction));
                    if (it==cells.end()) continue;
                    auto &c=it->second;
                    if (c.last_hit==i || c.last_free==i) continue;
                    c.last_free=i;
                    ++c.free_views;
                }
            }
            begin=end;
        }
        for (auto &[k,c]:cells)
            c.transient=c.free_views>=3 && c.hits<=4 && c.free_views>=2*c.hits && !nextToSurface(k);
        for (const auto &p:input) {
            const Eigen::Vector3f v=p.getVector3fMap();
            if (!v.allFinite()) continue;
            (cells.at(key(v)).transient ? removed : kept).push_back(p);
        }
    }
};
}
