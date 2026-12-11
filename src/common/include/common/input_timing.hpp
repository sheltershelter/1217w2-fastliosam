#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <iomanip>
#include <locale>
#include <memory>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace navigation_diagnostics
{
// Updated on the owning node's existing control thread. No worker, blocking I/O,
// parameter change or control decision is introduced by this observer.
class InputTiming
{
  using Clock = std::chrono::steady_clock;

public:
  InputTiming(const rclcpp::Node::SharedPtr & node, const std::string & topic)
  : node_(node), publisher_(node->create_publisher<std_msgs::msg::String>(
      topic, rclcpp::QoS(5).best_effort())) {}

  void begin_cycle()
  {
    const auto now = Clock::now();
    loop_gap_ms_ = loops_ ? milliseconds(cycle_start_, now) : 0.0;
    cycle_start_ = now;
    cycle_cpu_ns_ = thread_cpu_ns();
    ++loops_;
  }

  void callbacks_finished() {callbacks_end_ = Clock::now();}

  void odom_received(const builtin_interfaces::msg::Time & stamp)
  {
    const auto now = Clock::now();
    const auto ros_now = node_->now();
    callback_gap_sec_ = callbacks_ ? milliseconds(last_callback_, now) / 1000.0 : 0.0;
    last_callback_ = now;
    last_entry_age_sec_ = stamp_age(stamp, ros_now);
    const auto ns = int64_t(stamp.sec) * 1000000000LL + stamp.nanosec;
    if (callbacks_ && ns < last_stamp_ns_) ++stamp_regressions_;
    last_stamp_ns_ = ns;
    ++callbacks_;
  }

  void odom_accepted(const builtin_interfaces::msg::Time & stamp)
  {
    last_accepted_ = Clock::now();
    callback_duration_ms_ = milliseconds(last_callback_, last_accepted_);
    accepted_stamp_ = stamp;
    ++accepted_;
  }

  void publish()
  {
    // Diagnostic traffic must not make control wait for an absent/slow recorder.
    if (publisher_->get_subscription_count() == 0) return;
    const auto now = Clock::now();
    const auto ros_now = node_->now();
    const int64_t cpu_ns = thread_cpu_ns();
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(9)
        << "{\"stamp_ns\":" << ros_now.nanoseconds()
        << ",\"loop_count\":" << loops_
        << ",\"loop_gap_ms\":" << loop_gap_ms_
        << ",\"spin_ms\":" << milliseconds(cycle_start_, callbacks_end_)
        << ",\"compute_ms\":" << milliseconds(callbacks_end_, now)
        << ",\"work_ms\":" << milliseconds(cycle_start_, now)
        << ",\"odom_callback_count\":" << callbacks_
        << ",\"odom_accepted_count\":" << accepted_
        << ",\"odom_stamp_regressions\":" << stamp_regressions_
        << ",\"odom_last_stamp_ns\":";
    if (callbacks_) out << last_stamp_ns_; else out << "null";
    field(out, "work_cpu_ms", (cpu_ns - cycle_cpu_ns_) / 1000000.0,
      cycle_cpu_ns_ >= 0 && cpu_ns >= cycle_cpu_ns_);
    field(out, "odom_entry_age_sec", last_entry_age_sec_, callbacks_ != 0);
    field(out, "odom_callback_gap_sec", callback_gap_sec_, callbacks_ > 1);
    field(out, "odom_since_callback_sec", milliseconds(last_callback_, now) / 1000.0, callbacks_ != 0);
    field(out, "odom_accepted_age_sec", stamp_age(accepted_stamp_, ros_now), accepted_ != 0);
    field(out, "odom_since_accepted_sec", milliseconds(last_accepted_, now) / 1000.0, accepted_ != 0);
    field(out, "odom_callback_duration_ms", callback_duration_ms_, accepted_ != 0);
    out << '}';
    std_msgs::msg::String message;
    message.data = out.str();
    publisher_->publish(message);
  }

private:
  static double milliseconds(Clock::time_point a, Clock::time_point b)
  {return std::chrono::duration<double, std::milli>(b - a).count();}

  static int64_t thread_cpu_ns()
  {
    timespec value{};
    if (::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value) != 0) return -1;
    return int64_t(value.tv_sec) * 1000000000LL + value.tv_nsec;
  }

  static double stamp_age(const builtin_interfaces::msg::Time & stamp, const rclcpp::Time & now)
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return NAN;
    return (now - rclcpp::Time(stamp, now.get_clock_type())).seconds();
  }

  static void field(std::ostringstream & out, const char * key, double value, bool available)
  {
    out << ",\"" << key << "\":";
    if (available && std::isfinite(value)) out << value; else out << "null";
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  Clock::time_point cycle_start_{}, callbacks_end_{}, last_callback_{}, last_accepted_{};
  uint64_t loops_{0}, callbacks_{0}, accepted_{0}, stamp_regressions_{0};
  int64_t last_stamp_ns_{0};
  int64_t cycle_cpu_ns_{-1};
  double loop_gap_ms_{0}, callback_gap_sec_{0}, last_entry_age_sec_{0}, callback_duration_ms_{0};
  builtin_interfaces::msg::Time accepted_stamp_{};
};
}  // namespace navigation_diagnostics
