#include <gtest/gtest.h>
#include "global_planning/smoothers/piecewise_jerk_smoother.h"
#include "global_planning/planners/TSHAstar.h"

TEST(Corridor, RejectOutsideUnknownHardAndMapReplacement)
{
    TSHAstar t;
    TSHAstar::TSHAstarParams p;
    p.map.continuous_terrain = true;
    p.map.retry_corridors = true;
    p.sample.path_dp.COLLISION_DISTANCE = 0.65;
    t.initParams(p);
    t.setMapInfo(0.2, 0, 0);
    cv::Mat1b map(30, 30, uchar{0});
    map(10, 10) = 255;
    map(10, 14) = 99;
    ASSERT_TRUE(t.setMap(map));
    EXPECT_FALSE(t.setStartPoint(-0.001, 0));
    EXPECT_FALSE(t.setEndPoint(NAN, 0));
    EXPECT_NE(t.rejectionReason(2.5, 2.1).find("unknown+hard"), std::string::npos);
    EXPECT_NE(t.rejectionReason(2.1, 2.1).find("nearest=unknown"), std::string::npos);
    EXPECT_NE(t.rejectionReason(2.9, 2.1).find("nearest=hard"), std::string::npos);
    EXPECT_TRUE(t.setStartPoint(.1, .1));
    EXPECT_TRUE(t.setEndPoint(5, 5));
    ASSERT_TRUE(t.setMap(map));
    std::vector<cv::Point2d> path(4);
    std::vector<std::vector<cv::Point2d>> aux(1);
    EXPECT_FALSE(t.getPath(path, aux));
    EXPECT_TRUE(path.empty() && aux.empty());
}

// 2026-12-11 16:08. Original grid in ROS row order, 255 means unknown.
// Each row of poses is [start x,y,yaw, goal x,y,yaw] in map, SI units.
TEST(Corridor, RecordedFieldGoals)
{
    cv::FileStorage file(FIELD_MAP, cv::FileStorage::READ);
    ASSERT_TRUE(file.isOpened());
    cv::Mat1b map;
    cv::Mat1d poses;
    file["cost"] >> map;
    file["poses"] >> poses;
    ASSERT_EQ(poses.rows, 15);
    const double r = file["resolution"], x = file["ox"], y = file["oy"];
    cv::Mat1f d;
    cv::distanceTransform(map < 99, d, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    for (bool soft : {false, true}) for (bool enabled : {false, true}) {
        TSHAstar t;
        TSHAstar::TSHAstarParams p;
        p.map.continuous_terrain = true;
        p.map.retry_corridors = enabled;
        p.map.soft_curvature = soft;
        p.sample.path_dp.COLLISION_DISTANCE = 0.65;
        t.initParams(p);
        t.setMapInfo(r, x, y);
        ASSERT_TRUE(t.setMap(map));
        for (int i = 1; i <= poses.rows; ++i) {
            SCOPED_TRACE(::testing::Message() << "goal=" << i << " retry=" << enabled << " soft=" << soft);
            const auto * q = poses.ptr<double>(i-1);
            const bool start = t.setStartPoint(q[0], q[1]);
            const bool goal = t.setEndPoint(q[3], q[4]);
            ASSERT_EQ(start, i > 8);
            ASSERT_EQ(goal, i != 6 && i != 7);
            if (!start || !goal) continue;
            ASSERT_TRUE(t.setStartPointYaw(q[2]) && t.setEndPointYaw(q[5]));
            std::vector<cv::Point2d> path;
            std::vector<std::vector<cv::Point2d>> aux;
            const bool ok = t.getPath(path, aux);
            if (enabled || i < 11 || i > 12) ASSERT_TRUE(ok);
            else if (!soft) ASSERT_FALSE(ok);
            if (!ok) {
                EXPECT_TRUE(path.empty() && aux.empty());
                continue;
            }
            ASSERT_GE(path.size(), 3u);
            EXPECT_LT(cv::norm(path.front()-cv::Point2d(q[0],q[1])), 1e-5);
            EXPECT_LT(cv::norm(path.back()-cv::Point2d(q[3],q[4])), 1e-5);
            if (!enabled && !soft) continue;
            for (size_t n = 1; n < path.size(); ++n) {
                const auto v = path[n]-path[n-1];
                for (int j = 0; j <= 200; ++j) {
                    const auto point = path[n-1] + v * (j/200.0);
                    const int row = std::floor((point.y-y)/r), col = std::floor((point.x-x)/r);
                    ASSERT_TRUE(row>=0 && col>=0 && row<d.rows && col<d.cols);
                    ASSERT_GE(d(row,col)*r, 0.65);
                }
                if (n < 2) continue;
                const auto u = path[n-1]-path[n-2];
                ASSERT_LE(2*std::abs(u.cross(v))/(cv::norm(u)*cv::norm(v)*cv::norm(u+v)), soft && !enabled ? 1.20 : 0.50);
            }
        }
    }
}

TEST(Corridor, SoftQpKeepsClearanceAndUpperLimit)
{
    using namespace Smoother;
    std::vector<cv::Point2d> line;
    std::vector<double> stations;
    for (int i=0;i<=8;++i) { line.emplace_back(2.5*i,0); stations.push_back(2.5*i); }
    auto ref = std::make_shared<Path::ReferencePath>(line, .1);
    PiecewiseJerkSmoother smoother({1,100,1000,7000},.6,{10,50,500}, 10.,2.,.10,2.2,3.2,10.);
    std::vector<std::pair<double,double>> bounds(line.size(), {-10.,10.});
    std::vector<cv::Point2d> path;
    bool retryable = false;
    const auto solve = [&](double cap) {
        return smoother.Solve(ref,bounds,stations,{0,0,0},{0,0,0},path,&retryable,1.0,cap);
    };
    // Initial lateral velocity and acceleration are zero, so l(2.5)=l''(2.5)*6.25/6 (grid units).
    bounds[1] = {.12,.14};
    EXPECT_FALSE(solve(0));
    EXPECT_TRUE(retryable);
    EXPECT_FALSE(solve(.11));
    ASSERT_TRUE(solve(.24));
    EXPECT_FALSE(retryable);
    ASSERT_EQ(path.size(),line.size());
    for (size_t i=0;i<path.size();++i) {
        EXPECT_GE(path[i].y,bounds[i].first-1e-5);
        EXPECT_LE(path[i].y,bounds[i].second+1e-5);
    }
    EXPECT_NEAR(path.back().y,0.,1e-6);
    bounds[1] = {.30,.31};
    EXPECT_FALSE(solve(.24));
    EXPECT_TRUE(path.empty());
}

TEST(Corridor, CheckGeometricCurvatureBeforeReserving)
{
    EXPECT_FALSE(TSHAstar::validCurvature({{0,0},{1,0},{.5,0}}, 1.2));
    EXPECT_FALSE(TSHAstar::validCurvature({{0,0},{1,0},{1,1}}, 3.0));
    EXPECT_FALSE(TSHAstar::validCurvature({{0,0},{1,0},{NAN,1}}, 1.2));
    const std::vector<cv::Point2d> bend{{0,0},{1,0},{1.8,.6}};
    EXPECT_FALSE(TSHAstar::validCurvature(bend, .5));
    EXPECT_TRUE(TSHAstar::validCurvature(bend, 1.2));
}
