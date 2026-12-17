// Isolated, open-loop test only. No controller or vehicle commands.
// Each row contains a paired scan, pose, twist and most recent reference path.
#include "lattice_planner/lattice_planner.h"
#include <thread>
#include <iostream>
#include <iomanip>
#include <cstdlib>

struct CurveReplay {
    static void tightArc(Lattice & p) {
        p.path_pdt.clear();
        for (int i = 0; i <= 24; ++i) {
            float a = i*.1f;
            p.path_pdt.push_back({.5f*std::sin(a), .5f*(1-std::cos(a)), a*.5f, a, 2.f});
        }
        p.path_local = p.previous_terrain_path_ = p.path_pdt;
        p.slow_curve_active_ = true;
    }

    // Coupled to test_curve_control on localhost. Both sides integrate the same
    // two 50 ms commands per planner tick, with no transport delay or slip.
    static void feedback(Lattice & p, const nav_msgs::OccupancyGrid::SharedPtr & grid) {
        using Twist = geometry_msgs::msg::Twist;
        int ticks = 0, slow = 0, replans = 0;
        auto & v = p.state_now;
        const double deadband = std::getenv("CURVE_DEADBAND") ? std::stod(std::getenv("CURVE_DEADBAND")) : 0.0;
        const bool fixed_arc = deadband > 0 && !std::getenv("CURVE_REFIT");
        const int cycles = deadband > 0 ? 12 : 30;
        if (fixed_arc) tightArc(p);
        else v = {0,3,.3f,0,0};
        for (int i=-4; i<=16; ++i) p.path_ref.push_back({i*.25f,0,0,0,0});
        auto cmds = p.node_->create_subscription<Twist>("/offline_curve/cmd", 10, [&](const Twist & m) {
            // Simplified breakaway model: both wheels remain still below the threshold.
            const bool stuck = m.linear.x + 1e-8 < deadband;
            v.u = stuck ? 0.0 : m.linear.x;
            v.w = stuck ? 0.0 : m.angular.z;
            v.x += .05*v.u*std::cos(v.yaw+.025*v.w);
            v.y += .05*v.u*std::sin(v.yaw+.025*v.w);
            v.yaw += .05*v.w;
            ++ticks;
        });
        auto wait = [&](auto ready) {
            for (int i=0; i<1000; ++i) {
                rclcpp::spin_some(p.node_);
                if (ready()) return;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            throw std::runtime_error("feedback timeout at command " + std::to_string(ticks));
        };
        wait([&]{return cmds->get_publisher_count() && p.curve_trajectory_pub_->get_subscription_count();});
        for (int i=0; i<cycles; ++i) {
            if (deadband > 0 || i%2 == 0) {
                grid->header.stamp.nanosec = i*1000000;
                p.LocalMapCallback(grid);
            }
            if (fixed_arc) {
                // Keep kappa=2 fixed. Recompute the actual envelope on each fresh grid.
                if (!p.StartTurnSweepClear(p.path_pdt, 0, true)) throw std::runtime_error("blocked test arc");
            } else if (!p.GetLocalPath()) throw std::runtime_error("short path");
            else if (p.WhetherReplan()) {
                p.GenTrajectory();
                ++replans;
            }
            if (p.path_pdt.empty()) throw std::runtime_error("empty refit at tick " + std::to_string(i));
            std::cout << i << ',' << v.x << ',' << v.y << ',' << v.yaw << ',' << v.u << ',' << v.w
                      << ',' << p.slow_curve_active_ << ',' << p.path_pdt.front().c << '\n';
            slow += p.slow_curve_active_;
            p.GenPathMsg();
            p.PubPdtPath();
            wait([&]{return ticks == 2*(i+1);});
        }
        if (!slow || v.x < (deadband > 0 ? .01f : .03f)) throw std::runtime_error("no slow forward motion");
        std::cout << "planner cycles=" << cycles << " replans=" << replans << " slow=" << slow
                  << " commands=" << ticks << " x=" << v.x << " y=" << v.y << " yaw=" << v.yaw << '\n';
    }

    static void cycles(Lattice & p) {
        using Curve = common::msg::CurveProfiledPath;
        const auto check = [](bool ok, const char * message) {
            if (!ok) throw std::runtime_error(message);
        };
        auto grid = std::make_shared<nav_msgs::OccupancyGrid>();
        grid->header.frame_id = "veh";
        grid->header.stamp.sec = 1;
        grid->info.origin.orientation.w = 1;
        grid->info.origin.position.x = grid->info.origin.position.y = -15;
        grid->info.resolution = .3;
        grid->info.width = grid->info.height = 100;
        grid->data.assign(10000,0);
        p.LocalMapCallback(grid);
        p.source_path_stamp_.sec = 1;
        p.terrain_plan_map_stamp_ = p.map_stamp_;
        p.replan_by_new_path = false;
        p.state_now = {};
        check(p.map_flag && p.enable_slow_curve_retry_, "invalid test setup");
        if (std::getenv("CURVE_FEEDBACK")) return feedback(p, grid);
        Curve received;
        int count = 0, legacy = 0;
        auto sub = p.node_->create_subscription<Curve>("/offline_cycles/profile", 1, [&](const Curve & m) {
            ++count;
            received = m;
        });
        auto old = p.node_->create_subscription<common::msg::SpeedProfiledPath>(
            "/local_planning/speed_profiled_path", 1, [&](const common::msg::SpeedProfiledPath & m) {
                check(m.path.poses.empty() && m.target_speed_mps == 0, "legacy path leaked");
                ++legacy;
            });
        const auto publish = [&]() {
            int prev = count;
            p.GenPathMsg();
            p.PubPdtPath();
            for (int i=0; i<100 && (prev == count || prev == legacy); ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(3));
                rclcpp::spin_some(p.node_);
            }
            check(count == prev+1 && legacy == count, "missing publication");
        };
        tightArc(p);
        for (int i=0; i<4; ++i) {
            if (i == 1) {
                p.state_now.u = .15f; p.state_now.w = .27f;
                check(std::abs(p.SlowCurveStartK(true)-1.8)<1e-5, "measured initial curvature");
                p.state_now.w = -.27f;
                check(std::abs(p.SlowCurveStartK(true)+1.8)<1e-5, "wrong turn sign");
                p.state_now.w = .27f;
            }
            if (i == 2) {
                p.state_now.u = .152f; p.state_now.w = .305f;
                check(!p.SlowCurveMotionAllowed(.15,false), "entry used maintenance tolerance");
            }
            if (i == 3) {
                p.state_now.u = .01f; p.state_now.w = 0;
                check(p.SlowCurveStartK(true)==2, "lost prior at low speed");
            }
            check(!p.WhetherReplan(), "expected reused path");
            check(p.path_pdt_veh.front().c == 2, "transform lost curvature");
            publish();
            const auto & m = received.trajectory;
            check(received.slow_curve && m.profile_curvatures.size() == 25, "missing curve");
            check(std::abs(received.speed_cap_mps-.15)<1e-6 &&
                  std::abs(received.acceleration_cap_mps2-.075)<1e-6, "wrong command limits");
            for (std::size_t n=0; n<m.profile_curvatures.size(); ++n)
                check(m.profile_curvatures[n] == 2 && m.profile_speeds_mps[n] <= .150001f, "wrong profile");
            check(std::abs(m.target_speed_mps-.15)<1e-6 &&
                  std::abs(m.profile_speeds_mps.front()-.15)<1e-6, "first sample pinned to measured speed");
        }
        // Leaving the first cap unpinned must still respect a tighter speed limit.
        p.state_now = {};
        const auto cruise = p.terrain_cruise_speed_;
        p.terrain_cruise_speed_ = .08;
        const auto limited = p.EvaluateTerrain(p.path_pdt_veh, 0, true, true, true);
        p.terrain_cruise_speed_ = cruise;
        check(std::abs(limited.speed-.08)<1e-6 && std::abs(limited.speeds.front()-.08)<1e-6,
              "station-zero speed ignored tighter ceiling");
        check(p.TryContinueSlowCurve(2), "clear tail was rejected");
        grid->data[52*100+51] = 100;
        grid->header.stamp.nanosec = 1;
        p.LocalMapCallback(grid);
        check(!p.TryContinueSlowCurve(2), "new obstacle failed to block retained path");
        grid->data[52*100+51] = 0;
        grid->header.stamp.nanosec = 2;
        p.LocalMapCallback(grid);
        const auto late = p.previous_terrain_path_[13];
        p.state_now = {late.x,late.y,late.phi,.15f,.30f};
        check(!p.TryContinueSlowCurve(2), "retention bound rolled");
        p.state_now = {0,0,0,.156f,.3f};
        publish();
        check(received.trajectory.path.poses.empty() && !received.slow_curve && !p.slow_curve_active_,
              "continued over speed cap");
        // Open-ground case 76. Refit on changed map stamps, keeping the pose
        // fixed to isolate initial curvature from tracking and grid motion.
        for (int i=-4; i<=16; ++i) p.path_ref.push_back({i*.25f,0,0,0,0});
        p.state_now = {0,3,.3f,0,0};
        check(p.GetLocalPath() && p.SelectFrenetTrajectory() && p.slow_curve_active_, "initial recovery");
        for (int i=1; i<=3; ++i) {
            p.terrain_plan_map_stamp_ = p.map_stamp_;
            grid->header.stamp.nanosec = 10000000*i;
            p.LocalMapCallback(grid);
            p.state_now.u = .15f; p.state_now.w = -.27f;
            check(p.WhetherReplan() && p.SelectFrenetTrajectory() && p.slow_curve_active_, "slow replan");
            check(std::abs(p.path_pdt.front().c+1.8)<1e-4, "refit lost measured initial curvature");
            publish();
        }
        std::cout << "PASS reuse=4 retained_obstacle_rejected=1 over_limit_stop=1 refit=3 legacy_stops=" << legacy << '\n';
    }

    static void run(Lattice & planner) {
        auto grid = std::make_shared<nav_msgs::OccupancyGrid>();
        grid->header.frame_id = "veh";
        grid->info.origin.orientation.w = 1;
        auto & info = grid->info;
        auto & vehicle = planner.state_now;
        int count;
        double sec;
        while (std::cin >> sec >> vehicle.x >> vehicle.y >> vehicle.yaw >> vehicle.u >> vehicle.w
               >> info.width >> info.height >> info.resolution
               >> info.origin.position.x >> info.origin.position.y >> count) {
            if (count < 3 || count > 10000 || info.width != 100 || info.height != 100)
                throw std::runtime_error("invalid replay frame");
            planner.path_ref.assign(count, {});
            for (auto & p : planner.path_ref) std::cin >> p.x >> p.y;
            grid->data.resize(info.width * info.height);
            for (auto & c : grid->data) {
                int cost;
                if (!(std::cin >> cost) || cost < -1 || cost > 100) throw std::runtime_error("invalid grid");
                c = cost;
            }
            // ROS time does not advance in this fixture. Use a fixed 160 ms
            // arrival delay for both variants, independently of wall time.
            grid->header.stamp = rclcpp::Time(1000000000LL, RCL_ROS_TIME);
            planner.LocalMapCallback(grid);
            if (!planner.map_flag) throw std::runtime_error("rejected grid");
            std::cout << std::setprecision(10) << sec << ' ';
            if (!planner.GetLocalPath()) { std::cout << "short\n"; continue; }
            const auto & a = planner.path_local.front();
            if (planner.near_index_ref_path <= 1 &&
                std::abs(std::remainder(a.phi-vehicle.yaw, 2*M_PI)) > 35*M_PI/180) {
                std::cout << "alignment\n"; continue;
            }
            if (planner.FrontObstacleInStoppingSweep(std::abs(vehicle.u),vehicle.w,nullptr)) {
                std::cout << "blocked\n"; continue;
            }
            for (bool enabled : {false,true}) {
                planner.enable_slow_curve_retry_=enabled;
                planner.have_terrain_offset_=false;
                planner.previous_terrain_path_.clear();
                planner.slow_curve_active_=false;
                const auto start = std::chrono::steady_clock::now();
                bool ok = planner.SelectFrenetTrajectory();
                const auto elapsed = std::chrono::duration<double,std::milli>(
                    std::chrono::steady_clock::now()-start).count();
                const bool slow = planner.slow_curve_active_;
                double k=0, vmax=0, wmax=0, accel=0, length=0;
                if (ok) {
                    const auto profile = planner.EvaluateTerrain(planner.path_pdt_veh,0,true,slow);
                    if (!(profile.speed>0) || profile.s.size()<2 ||
                        !planner.StartTurnSweepClear(planner.path_pdt,0,slow))
                        throw std::runtime_error("profile or sweep invalid");
                    for (size_t i=0;i<profile.s.size();++i) {
                        const double v=profile.speeds[i], c=profile.curvatures[i];
                        if (!std::isfinite(v+c) || v<=0) throw std::runtime_error("invalid profile");
                        k=std::max(k,std::abs(c));
                        vmax=std::max(vmax,v);
                        wmax=std::max(wmax,std::abs(v*c));
                        if (i) {
                            const double prev=profile.speeds[i-1];
                            const double dt=2*(profile.s[i]-profile.s[i-1])/(v+prev);
                            if (!(dt>0)) throw std::runtime_error("nonpositive interval");
                            accel=std::max(accel,std::abs(v*c-prev*profile.curvatures[i-1])/dt);
                        }
                    }
                    length=planner.path_pdt.back().s;
                    if (wmax>planner.W_MAX+1e-5 || (slow && (vmax>planner.slow_curve_speed_+1e-5 ||
                        accel>planner.slow_curve_yaw_accel_+1e-4)))
                        throw std::runtime_error("velocity envelope exceeded");
                }
                std::cout << ok << ' ' << slow << ' ' << k << ' ' << vmax << ' ' << wmax << ' '
                          << accel << ' ' << length << ' ' << elapsed << ' ';
            }
            std::cout << '\n';
        }
        if (!std::cin.eof()) throw std::runtime_error("incomplete replay");
    }
};

int main(int argc, char ** argv) {
    const auto env=[](const char * key){const char * v=std::getenv(key); return v ? v : "";};
    if (std::string(env("ROS_LOCALHOST_ONLY"))!="1" || std::string(env("ROS_DOMAIN_ID"))!="197") return 2;
    rclcpp::init(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("local_planning");
    auto clock=node->get_clock()->get_clock_handle();
    if (rcl_enable_ros_time_override(clock)!=RCL_RET_OK ||
        rcl_set_ros_time_override(clock,1160000000LL)!=RCL_RET_OK) return 3;
    {
        Lattice planner(node);
        if (std::string(env("CURVE_CYCLES"))=="1") CurveReplay::cycles(planner);
        else CurveReplay::run(planner);
    }
    rclcpp::shutdown();
}
