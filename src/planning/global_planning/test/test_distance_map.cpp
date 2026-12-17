#include <gtest/gtest.h>
#include "global_planning/map/distance_map.h"

TEST(DistanceMap, SamplesAreAtOccupancyCellCenters)
{
  cv::Mat values(3, 4, CV_32FC1);
  for (int row = 0; row < values.rows; ++row) {
    for (int col = 0; col < values.cols; ++col) {
      values.at<float>(row, col) = 10.0f * row + col;
    }
  }
  Map::DistanceMap map(values);
  EXPECT_DOUBLE_EQ(map.GetDistance(0.5, 0.5), 0.0);
  EXPECT_DOUBLE_EQ(map.GetDistance(1.5, 1.5), 11.0);
  EXPECT_DOUBLE_EQ(map.GetDistance(2.5, 1.5), 12.0);
  EXPECT_DOUBLE_EQ(map.GetDistance(1.0, 1.0), 5.5);
}

TEST(DistanceMap, UnknownBorderDoesNotShiftTheVehicleTowardAnObstacle)
{
  // A one-cell-wide obstacle in column 2; cell-center distances are 2, 1, 0.
  cv::Mat values(3, 3, CV_32FC1);
  for (int row = 0; row < values.rows; ++row) {
    values.at<float>(row, 0) = 2.0f;
    values.at<float>(row, 1) = 1.0f;
    values.at<float>(row, 2) = 0.0f;
  }
  Map::DistanceMap map(values);
  EXPECT_DOUBLE_EQ(map.GetDistance(1.5, 1.5), 1.0);
  EXPECT_NEAR(map.GetDistance(1.75, 1.5), 0.75, 1e-12);
  EXPECT_TRUE(map.IsInside(0.0, 0.0));
  EXPECT_FALSE(map.IsInside(3.0, 1.0));
}

TEST(DistanceMap, SubsegmentRejectsCornerAndInvalidCoordinates)
{
  cv::Mat1f d(3, 3, 5.0f);
  d(1, 0) = 3.0f;
  Map::DistanceMap map(d);
  EXPECT_FALSE(map.ClearCellBox({.95,.95}, {1.05,1.05}, 3.25));
  EXPECT_TRUE(map.ClearCellBox({.95,.95}, {1.05,1.05}, 3.0));
  EXPECT_FALSE(map.ClearCellBox({-.01,0}, {.1,0}, 3.0));
}
