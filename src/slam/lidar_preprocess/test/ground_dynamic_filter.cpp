#include "lidar_preprocess/dynamic_ground_filter.h"
#include "lidar_preprocess/scan_ground_filter.h"

#include <cstdlib>
#include <iostream>
#include <numeric>

namespace {
using Cloud = pcl::PointCloud<pcl::PointXYZI>;

void add(Cloud & cloud, float x, float y, float z)
{
    pcl::PointXYZI point;
    point.x = x;
    point.y = y;
    point.z = z;
    point.intensity = 0.0f;
    cloud.push_back(point);
}

void require(bool okay, const char * message)
{
    if (!okay) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}
}  // namespace

int main()
{
    constexpr float road_z = -0.1225f;
    Cloud scan;
    for (int i = 2; i <= 12; ++i) add(scan, i * 0.5f, 0.0f, road_z);
    const auto flat_count = scan.size();
    for (const float height : {0.15f, 0.25f, 0.35f}) add(scan, 3.0f, 0.0f, road_z + height);
    std::vector<std::size_t> candidates(scan.size());
    std::iota(candidates.begin(), candidates.end(), std::size_t{0});
    const auto non_ground = lidar_preprocess::classify_scan_ground(
        scan, candidates, road_z, lidar_preprocess::ScanGroundFilterSettings{});
    require(non_ground.size() == scan.size(), "classification must cover the input scan");
    for (std::size_t i = 0; i < flat_count; ++i)
        require(!non_ground[i], "flat road classified as obstacle");
    for (std::size_t i = flat_count; i < non_ground.size(); ++i)
        require(non_ground[i], "low obstacle classified as ground");

    Cloud dynamic, ground, kept, rejected;
    add(dynamic, 3.0f, 0.0f, 0.8f);
    add(ground, 3.0f, 0.0f, road_z);
    add(ground, 3.35f, 0.35f, road_z);
    add(ground, 6.0f, 0.0f, road_z);
    const auto filter = [&](int dilation, Cloud * output = nullptr) {
        return lidar_preprocess::filter_ground_near_dynamic_cells(
            dynamic, ground, 0.4, 200, dilation, kept, output);
    };
    require(filter(1, &rejected) == 2 && kept.size() == 1 && kept[0].x == 6.0f &&
        rejected.size() == 2, "one-cell dilation must exclude same and neighboring ground cells");
    require(filter(0) == 1 && kept.size() == 2, "zero dilation must only exclude the same cell");
    require(filter(1, &dynamic) == 2 && dynamic.size() == 3, "must support appending to dynamic input");
    dynamic.clear();
    require(filter(1) == 0 && kept.size() == 3, "empty dynamic cloud must preserve ground");
}
