#include "global_planning/map/distance_map.h"

#include <algorithm>
#include <cmath>

namespace Map
{
void DistanceMap::SetMap(const cv::Mat & cv_map)
{
    distance_map_.release();
    if (cv_map.empty())
    {
        return;
    }

    // GlobalPlanning copies OccupancyGrid row y directly into cv_map. Search
    // and Frenet samples share that same y; reflecting only distances makes
    // them test obstacles at a different physical position.
    distance_map_ = cv_map.clone();
}

bool DistanceMap::IsInside(const double x, const double y) const
{
    if (distance_map_.empty())
    {
        return false;
    }
    return x >= 0.0 && y >= 0.0 &&
           x < static_cast<double>(distance_map_.cols) &&
           y < static_cast<double>(distance_map_.rows);
}

bool DistanceMap::ClearCellBox(cv::Point2d a, cv::Point2d b, double clearance) const
{
    if (!IsInside(a) || !IsInside(b)) return false;
    // At most four cells for a subsegment shorter than a grid cell. Include
    // both sides of a diagonal crossing even if the corner is barely touched.
    for (int y = static_cast<int>(std::min(a.y,b.y)); y <= std::max(a.y,b.y); ++y)
        for (int x = static_cast<int>(std::min(a.x,b.x)); x <= std::max(a.x,b.x); ++x)
            if (!(distance_map_.at<float>(y,x) >= clearance)) return false;
    return true;
}

double DistanceMap::GetDistance(const double x, const double y) const
{
    if (distance_map_.empty())
    {
        return 0.0;
    }

    // Path coordinates measure from the OccupancyGrid origin (a cell corner),
    // while distance-transform samples live at cell centers, i + 0.5.
    const double clamped_x = std::max(0.0, std::min(x - 0.5, static_cast<double>(distance_map_.cols - 1)));
    const double clamped_y = std::max(0.0, std::min(y - 0.5, static_cast<double>(distance_map_.rows - 1)));
    const int x0 = static_cast<int>(std::floor(clamped_x));
    const int y0 = static_cast<int>(std::floor(clamped_y));
    const int x1 = std::min(x0 + 1, distance_map_.cols - 1);
    const int y1 = std::min(y0 + 1, distance_map_.rows - 1);
    const double dx = clamped_x - x0;
    const double dy = clamped_y - y0;

    const float v00 = distance_map_.at<float>(y0, x0);
    const float v01 = distance_map_.at<float>(y0, x1);
    const float v10 = distance_map_.at<float>(y1, x0);
    const float v11 = distance_map_.at<float>(y1, x1);

    const double v0 = v00 * (1.0 - dx) + v01 * dx;
    const double v1 = v10 * (1.0 - dx) + v11 * dx;
    return v0 * (1.0 - dy) + v1 * dy;
}

} // namespace Map
