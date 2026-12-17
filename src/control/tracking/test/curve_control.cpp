#include "tracking/path_follow.h"
#include "tracking/lqr_solver.hpp"
#include <cstdlib>
#include <iostream>
#include <thread>
#include <stdexcept>
#include <cmath>

namespace {
void check(bool ok, const char * message) {
  if (!ok) throw std::runtime_error(message);
}
}

struct CurveControlTest {
  static void alignment(PathFollow & f) {
    check(f.alignment_max_drift_m_ == .50, "W2 tracking drift setting");
    check(f.alignment_max_ndt_age_sec_ == .50 && f.alignment_max_map_age_sec_ == .50 && f.alignment_wheel_feedback_,
          "W2 alignment tracking tolerances");
    auto clock = f.node_->get_clock()->get_clock_handle();
    check(rcl_enable_ros_time_override(clock)==RCL_RET_OK &&
          rcl_set_ros_time_override(clock,2000000000LL)==RCL_RET_OK, "freeze alignment clock");
    const auto now = f.node_->now();
    auto & mode = f.planner_mode_;
    mode.mode = common::msg::NavigationFallback::START_ALIGNMENT;
    mode.goal_stamp = f.goal_stamp_ = now;
    mode.issued_at = now;
    mode.valid_until = now + rclcpp::Duration::from_seconds(.2);
    f.planner_mode_received_ = std::chrono::steady_clock::now();
    f.last_global_path_goal_ = now;
    f.alignment_wheel_stamp_ = now;
    f.alignment_wheel_received_ = std::chrono::steady_clock::now();
    f.alignment_wheel_valid_ = true;
    f.alignment_global_route_valid_ = f.localization_flag_ = true;
    f.tf_stamp_ = f.localization_stamp_ = now;
    mode.ndt_pose.header.stamp = now;
    mode.ndt_pose.header.frame_id = "map";
    mode.ndt_pose.pose.orientation.w = 1;
    f.state_now = {};
    f.state_now.x = .5f;
    check(!f.StartAlignmentInputsFresh(), "no distant authorization without checked TF");
    geometry_msgs::msg::TransformStamped tf;
    tf.header = mode.ndt_pose.header;
    tf.child_frame_id = "veh";
    tf.transform.rotation.w = 1;
    tf.transform.translation.x = .5;
    check(f.buffer_.setTransform(tf, "test"), "set checked TF");
    check(f.StartAlignmentInputsFresh(), "checked shift at 0.50 m");
    f.state_now.x = .501f;
    check(!f.StartAlignmentInputsFresh(), "reject above 0.50 m");
    f.state_now.x = .3f;
    check(!f.StartAlignmentInputsFresh(), "newer unchecked position cannot use old permission");
    f.state_now.x = 0;
    mode.ndt_pose.header.stamp = now - rclcpp::Duration::from_seconds(.365);
    for (float speed : {.069f, -.069f, .08f, -.08f}) {
      f.measured_linear_ = speed;
      check(f.StartAlignmentInputsFresh(), "within W2 odometry and map age limits");
    }
    for (float speed : {.081f, -.081f}) {
      f.measured_linear_ = speed;
      check(f.StartAlignmentInputsFresh(), "wheel feedback overrides INS speed in W2");
      f.alignment_wheel_speed_ = .10;
      check(f.StartAlignmentInputsFresh(), "accept 0.10 m/s wheel feedback");
      f.alignment_wheel_speed_ = .1001;
      check(!f.StartAlignmentInputsFresh(), "wheel movement veto");
      f.alignment_wheel_speed_ = 0;
      f.alignment_wheel_valid_ = false;
      check(!f.StartAlignmentInputsFresh(), "invalid wheel cannot use INS");
      f.alignment_wheel_valid_ = true;
    }
    f.measured_linear_ = 0;
    for (auto stamp : {&mode.ndt_pose.header.stamp, &f.localization_stamp_, &f.tf_stamp_}) {
      *stamp = now - rclcpp::Duration::from_nanoseconds(500000000);
      check(f.StartAlignmentInputsFresh(), "500 ms inclusive");
      *stamp = now - rclcpp::Duration::from_nanoseconds(500000001);
      check(!f.StartAlignmentInputsFresh(), "reject above 500 ms");
      *stamp = now;
    }
    f.alignment_wheel_stamp_ = now - rclcpp::Duration::from_seconds(.26);
    check(!f.StartAlignmentInputsFresh(), "stale wheel");
    f.alignment_wheel_stamp_ = now;
    mode.valid_until = now;
    check(!f.StartAlignmentInputsFresh(), "keep permission expiry");
  }

  static void feedback(PathFollow & f) {
    auto clock = f.node_->get_clock()->get_clock_handle();
    check(rcl_enable_ros_time_override(clock)==RCL_RET_OK &&
          rcl_set_ros_time_override(clock,1160000000LL)==RCL_RET_OK, "clock");
    f.goal_stamp_.sec = 1;
    f.desPose_flag = true;
    f.des_pose_msg.pose.position.x = 4;
    auto & v = f.state_now;
    v = {};
    const double deadband = std::getenv("CURVE_DEADBAND") ? std::stod(std::getenv("CURVE_DEADBAND")) : 0.0;
    const bool fixed_arc = deadband > 0 && !std::getenv("CURVE_REFIT");
    const int cycles = deadband > 0 ? 12 : 30;
    int breakaway = 0;
    if (!fixed_arc) { v.y = 3; v.yaw = .3f; }
    double peak_v=0, peak_w=0, peak_a=0, peak_alpha=0;
    for (int i=0; i<cycles; ++i) {
      auto last = f.path_received_;
      for (int j=0; j<1000 && last==f.path_received_; ++j) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        rclcpp::spin_some(f.node_);
      }
      check(last != f.path_received_ && f.path_flag, "missing/invalid trajectory");
      f.stop_flag = false;
      f.control_state_ = PathFollow::ControlState::Tracking;
      for (int k=0; k<2; ++k) {
        f.BeginCycle();
        const auto u = f.last_published_linear_, w = f.last_published_angular_;
        if (!f.ComputeLqrCommand()) throw std::runtime_error(f.stop_reason_);
        f.PubCmd();
        const auto du = std::abs(f.cmd.linear.x-u)*20, dw = std::abs(f.cmd.angular.z-w)*20;
        check(!f.brake.data && std::abs(f.cmd.angular.z) <= .300001, "invalid feedback");
        if (f.curve_.active) {
          check(f.cmd.linear.x <= f.curve_.speed+1e-6 && du <= f.curve_.acceleration+1e-5 &&
                dw <= f.curve_.yaw_acceleration+1e-5, "slow command limits exceeded");
          peak_v = std::max(peak_v, f.cmd.linear.x);
          peak_w = std::max(peak_w, std::abs(f.cmd.angular.z));
          peak_a = std::max(peak_a, du);
          peak_alpha = std::max(peak_alpha, dw);
        }
        const bool stuck = f.cmd.linear.x + 1e-8 < deadband;
        if (deadband > 0) {
          if (fixed_arc) check(f.curve_.active && du <= .07501 && dw <= .30001, "tight arc limits");
          if (!breakaway && !stuck) breakaway = i*2+k+1;
        }
        v.linear = stuck ? 0.0 : f.cmd.linear.x;
        v.angular = stuck ? 0.0 : f.cmd.angular.z;
        v.x += .05*v.linear*std::cos(v.yaw+.025*v.angular);
        v.y += .05*v.linear*std::sin(v.yaw+.025*v.angular);
        v.yaw += .05*v.angular;
      }
    }
    if (deadband > 0) {
      std::cout << "deadband=" << deadband << " breakaway_tick=" << breakaway << " peak_v=" << peak_v << std::endl;
      check(breakaway > 0, "failed to clear simulated deadband");
      if (fixed_arc)
        check(breakaway == int(std::ceil(deadband*20/.075-1e-6)), "unexpected breakaway tick");
    }
    std::cout << "slow peak v=" << peak_v << " w=" << peak_w << " a=" << peak_a
              << " alpha=" << peak_alpha << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  static void run(PathFollow & f) {
    for (double speed : {.005, .0075, .05, .15, .2}) {
      const Eigen::Vector3d state(.05,.04,.20), ref(.02,.05,.18), q(1.5,1.5,3);
      const Eigen::Vector2d r(7,4), feed(speed,1.5*speed);
      Eigen::Vector2d expected, actual;
      check(scout_lqr::solve(state, ref, feed, q, r, .05, 100000, 1e-8, expected),
            "reference DARE failed");
      check(scout_lqr::solve(state, ref, feed, q, r, .05, 2000, .005, actual, true) &&
            (actual-expected).norm() < 1e-7, "slow LQR gain mismatch");
    }
    using Curve = common::msg::CurveProfiledPath;
    check(std::string(f.CmdPub->get_topic_name()) == "/offline_curve/cmd" &&
          std::string(f.BrakePub->get_topic_name()) == "/offline_curve/brake", "unsafe test topics");
    check(f.curve_trajectory_sub_ && !f.terrain_profiled_trajectory_sub_, "wrong input");
    if (std::getenv("CURVE_FEEDBACK")) return feedback(f);
    auto pub = f.node_->create_publisher<Curve>("/offline_curve/profile", 1);
    Curve m;
    auto & p = m.trajectory;
    m.slow_curve = true;
    m.speed_cap_mps = .15;
    m.acceleration_cap_mps2 = .075;
    m.yaw_rate_cap_radps = .30;
    m.yaw_acceleration_cap_radps2 = .30;
    p.target_speed_mps = .15;
    p.path.header.frame_id = "map";
    p.path.header.stamp.sec = 1;
    f.goal_stamp_ = p.path.header.stamp;
    f.desPose_flag = true;
    f.des_pose_msg.pose.position.x = 5;
    f.state_now = {};
    for (int i = 0; i <= 20; ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = .5*std::sin(i*.1);
      pose.pose.position.y = .5*(1-std::cos(i*.1));
      p.path.poses.push_back(pose);
      p.profile_s.push_back(i*std::sin(.05));
      p.profile_speeds_mps.push_back(.15f);
      p.profile_curvatures.push_back(2);
    }
    for (int i=0; i<100 && !f.path_flag; ++i) {
      p.map_stamp = f.node_->now();
      pub->publish(m);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      rclcpp::spin_some(f.node_);
    }
    check(f.curve_.active && f.path_flag, "failed to receive slow curve");
    f.stop_flag = false;
    f.control_state_ = PathFollow::ControlState::Tracking;
    if (!f.ComputeLqrCommand()) throw std::runtime_error(f.stop_reason_);
    f.PubCmd();
    check(f.cmd.linear.x > 0 && f.cmd.linear.x <= .003751 && std::abs(f.cmd.angular.z) <= .015001,
          "first cycle limits");
    f.active_terrain_target_speed_mps_ = .15;
    for (int i = 0; i < 50; ++i) {
      const auto v = f.last_published_linear_, w = f.last_published_angular_;
      f.cmd.linear.x = 1;
      f.cmd.angular.z = 1;
      f.PubCmd();
      check(f.cmd.linear.x <= .150001 && f.cmd.linear.x <= v+.003751 &&
            f.cmd.angular.z <= .300001 && f.cmd.angular.z <= w+.015001, "command exceeded ramp");
    }
    check(std::abs(f.cmd.linear.x-.15)<1e-6 && std::abs(f.cmd.angular.z-.3)<1e-6, "cap not reached");
    f.cmd.linear.x = f.cmd.angular.z = 0;
    f.PubCmd();
    check(std::abs(f.cmd.linear.x-.14625)<1e-6 && std::abs(f.cmd.angular.z-.285)<1e-6, "deceleration");
    // Large heading error must override the slow comfort ramp for braking.
    f.last_published_linear_ = .15;
    f.state_now.yaw = 1.0f;
    double stopping_distance = 0;
    int ticks = 0;
    while (f.last_published_linear_ > 1e-8 && ticks < 50) {
      f.BeginCycle();
      const auto v0 = f.last_published_linear_, w0 = f.last_published_angular_;
      check(f.ComputeLqrCommand() && f.cmd.linear.x == 0, "expected heading alignment");
      f.PubCmd();
      check(std::abs(f.cmd.angular.z - w0) <= .015001, "alignment yaw limit");
      stopping_distance += (v0 + f.cmd.linear.x)*.5/f.RATE;
      ++ticks;
    }
    std::cout << "alignment stop ticks=" << ticks << " distance=" << stopping_distance << std::endl;
    check(ticks == 8 && stopping_distance < .029, "slow ramp delayed alignment braking");
    f.state_now.yaw = 0;
    f.BeginCycle();
    f.last_published_linear_ = .15;
    f.cmd.linear.x = 0;
    f.PubCmd();
    check(std::abs(f.cmd.linear.x-.14625)<1e-6, "alignment leaked into next cycle");
    f.obstacle_speed_limit_mps_ = .04;
    f.PubCmd();
    check(f.cmd.linear.x <= .04, "obstacle protection");
    f.PubCmd(true);
    check(f.brake.data && f.cmd.linear.x == 0 && f.cmd.angular.z == 0, "emergency stop");
    auto accept = [&] {
      f.AcceptTerrainTrajectory(p.path, f.node_->now(), p.target_speed_mps, &p, &m);
    };
    p.path.header.stamp.sec = 2;
    m.acceleration_cap_mps2 = .1;
    accept();
    check(f.path_flag && f.curve_.acceleration == .075, "wrong goal replaced active limits");
    p.path.header.stamp.sec = 1;
    accept();
    check(!f.path_flag && f.stop_flag, "invalid acceleration accepted");
    m.slow_curve = false;
    m.speed_cap_mps = m.acceleration_cap_mps2 = m.yaw_rate_cap_radps = m.yaw_acceleration_cap_radps2 = 0;
    accept();
    check(f.path_flag && !f.curve_.active, "normal path retained slow limits");
    p.path.poses.clear();
    accept();
    check(!f.path_flag && f.stop_flag, "empty path accepted");
    alignment(f);
  }
};

int main(int argc, char **argv) {
  const auto * domain = std::getenv("ROS_DOMAIN_ID");
  const auto * local = std::getenv("ROS_LOCALHOST_ONLY");
  if (!domain || !local || std::string(domain)!="197" || std::string(local)!="1") return 2;
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<rclcpp::Node>("path_follow");
    PathFollow f(node);
    CurveControlTest::run(f);
  }
  rclcpp::shutdown();
}
