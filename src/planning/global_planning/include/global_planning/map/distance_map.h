#pragma once
#include <opencv2/core.hpp>


namespace Map
{
class DistanceMap
{
public:
    DistanceMap() = default;
    DistanceMap(const cv::Mat & cv_map) { SetMap(cv_map); }
    DistanceMap(const DistanceMap & grid_map) = delete;
    DistanceMap(DistanceMap && grid_map) = delete;
    DistanceMap & operator=(const DistanceMap & grid_map) = delete;
    DistanceMap & operator=(DistanceMap && grid_map) = delete;
    ~DistanceMap() = default;

    /// @brief 设置地图
    /// @param cv_map 图像地图
    void SetMap(const cv::Mat & cv_map);
    /// @brief 判断点是否在地图内
    /// @param x 点的 x 坐标
    /// @param y 点的 y 坐标
    /// @return 是否在地图内
    bool IsInside(const double x, const double y) const;
    /// @brief 判断点是否在地图内
    /// @param position 点的坐标
    /// @return 是否在地图内
    bool IsInside(const cv::Point2d & position) const
    {
        return IsInside(position.x, position.y);
    }
    /// @brief 获取距离
    /// @param x 点的 x 坐标
    /// @param y 点的 y 坐标
    /// @return 距离
    double GetDistance(const double x, const double y) const;
    /// @brief 获取距离
    /// @param position 点的坐标
    /// @return 距离
    double GetDistance(const cv::Point2d & position) const
    {
        return GetDistance(position.x, position.y);
    }
  
    // Conservative test of the grid cells enclosing a short subsegment.
    bool ClearCellBox(cv::Point2d a, cv::Point2d b, double clearance) const;

private:
    cv::Mat distance_map_;
};
} // namespace Map
