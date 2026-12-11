#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>

namespace ros
{

class Duration;

class Time
{
public:
  Time() : time_(0, 0, RCL_SYSTEM_TIME) {}
  explicit Time(double sec) : time_(static_cast<int64_t>(sec * 1e9), RCL_SYSTEM_TIME) {}
  explicit Time(const rclcpp::Time & time) : time_(time) {}
  Time(const builtin_interfaces::msg::Time & time) : time_(time, RCL_SYSTEM_TIME) {}

  static Time now()
  {
    return Time(rclcpp::Clock(RCL_SYSTEM_TIME).now());
  }

  double toSec() const { return time_.seconds(); }
  builtin_interfaces::msg::Time toMsg() const
  {
    return static_cast<builtin_interfaces::msg::Time>(time_);
  }
  operator builtin_interfaces::msg::Time() const { return toMsg(); }
  operator rclcpp::Time() const { return time_; }

  friend Duration operator-(const Time & lhs, const Time & rhs);
  friend Time operator+(const Time & lhs, const Duration & rhs);
  friend Time operator-(const Time & lhs, const Duration & rhs);

private:
  rclcpp::Time time_;
};

class Duration
{
public:
  Duration() : duration_(0, 0) {}
  explicit Duration(double sec) : duration_(rclcpp::Duration::from_seconds(sec)) {}
  explicit Duration(const rclcpp::Duration & duration) : duration_(duration) {}

  double toSec() const { return duration_.seconds(); }
  bool sleep() const
  {
    std::this_thread::sleep_for(std::chrono::nanoseconds(duration_.nanoseconds()));
    return true;
  }

  operator rclcpp::Duration() const { return duration_; }

  friend bool operator>(const Duration & lhs, const Duration & rhs)
  {
    return lhs.duration_ > rhs.duration_;
  }

  friend bool operator<(const Duration & lhs, const Duration & rhs)
  {
    return lhs.duration_ < rhs.duration_;
  }

  friend bool operator>=(const Duration & lhs, const Duration & rhs)
  {
    return lhs.duration_ >= rhs.duration_;
  }

  friend bool operator<=(const Duration & lhs, const Duration & rhs)
  {
    return lhs.duration_ <= rhs.duration_;
  }

private:
  rclcpp::Duration duration_;
};

inline Duration operator-(const Time & lhs, const Time & rhs)
{
  return Duration(static_cast<rclcpp::Duration>(lhs.time_ - rhs.time_));
}

inline Time operator+(const Time & lhs, const Duration & rhs)
{
  return Time(lhs.time_ + static_cast<rclcpp::Duration>(rhs));
}

inline Time operator-(const Time & lhs, const Duration & rhs)
{
  return Time(lhs.time_ - static_cast<rclcpp::Duration>(rhs));
}

class Rate
{
public:
  explicit Rate(double hz) : rate_(hz) {}
  void sleep() { rate_.sleep(); }

private:
  rclcpp::Rate rate_;
};

class TransportHints
{
public:
  TransportHints & tcpNoDelay() { return *this; }
};

class Subscriber
{
public:
  Subscriber() = default;
  explicit Subscriber(rclcpp::SubscriptionBase::SharedPtr subscription)
  : subscription_(std::move(subscription)) {}

private:
  rclcpp::SubscriptionBase::SharedPtr subscription_;
};

class Publisher
{
public:
  Publisher() = default;

  template<class MsgT>
  explicit Publisher(const typename rclcpp::Publisher<MsgT>::SharedPtr & publisher)
  {
    bind<MsgT>(publisher);
  }

  template<class MsgT>
  void bind(const typename rclcpp::Publisher<MsgT>::SharedPtr & publisher)
  {
    publisher_keepalive_ = publisher;
    publish_fn_ = [publisher](const void * msg) {
        publisher->publish(*static_cast<const MsgT *>(msg));
      };
    count_fn_ = [publisher]() { return publisher->get_subscription_count(); };
  }

  template<class MsgT>
  void publish(const MsgT & msg) const
  {
    if (publish_fn_) {
      publish_fn_(&msg);
    }
  }

  template<class MsgT>
  void publish(const std::shared_ptr<MsgT> & msg) const
  {
    if (msg) {
      publish(*msg);
    }
  }

  template<class MsgT>
  void publish(const std::shared_ptr<const MsgT> & msg) const
  {
    if (msg) {
      publish(*msg);
    }
  }

  size_t getNumSubscribers() const
  {
    return count_fn_ ? count_fn_() : 0U;
  }

private:
  std::shared_ptr<void> publisher_keepalive_;
  std::function<void(const void *)> publish_fn_;
  std::function<size_t()> count_fn_;
};

inline rclcpp::Logger get_logger()
{
  return rclcpp::get_logger("ros1_compat");
}

inline rclcpp::Clock & get_clock()
{
  static rclcpp::Clock clock(RCL_SYSTEM_TIME);
  return clock;
}

inline std::shared_ptr<rclcpp::Node> & global_node()
{
  static std::shared_ptr<rclcpp::Node> node;
  return node;
}

inline std::string & global_node_name()
{
  static std::string name = "ros1_compat";
  return name;
}

inline void init(int argc, char ** argv, const std::string & name)
{
  if (!rclcpp::ok()) {
    rclcpp::init(argc, argv);
  }
  global_node_name() = name;
}

inline void shutdown()
{
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

inline bool ok()
{
  return rclcpp::ok();
}

inline std::shared_ptr<rclcpp::Node> get_node()
{
  if (!global_node()) {
    global_node() = std::make_shared<rclcpp::Node>(global_node_name());
  }
  return global_node();
}

inline void spin()
{
  rclcpp::spin(get_node());
}

inline void spinOnce()
{
  rclcpp::spin_some(get_node());
}

class NodeHandle
{
public:
  explicit NodeHandle(const std::string & namespace_name = "")
  : node_(get_node()), namespace_name_(namespace_name)
  {
  }

  template<class T>
  void param(const std::string & name, T & value, const T & default_value)
  {
    value = node_->declare_parameter<T>(resolve(name), default_value);
  }

  template<class T>
  T param(const std::string & name, const T & default_value)
  {
    return node_->declare_parameter<T>(resolve(name), default_value);
  }

  template<class T>
  bool getParam(const std::string & name, T & value) const
  {
    return node_->get_parameter(resolve(name), value);
  }

  template<class T>
  void setParam(const std::string & name, const T & value)
  {
    node_->set_parameter(rclcpp::Parameter(resolve(name), value));
  }

  template<class MsgT>
  Publisher advertise(const std::string & topic, const int queue_size, const bool latch = false)
  {
    auto qos = rclcpp::QoS(std::max(1, queue_size));
    if (latch) {
      qos.transient_local();
      qos.reliable();
    }
    auto publisher = node_->create_publisher<MsgT>(resolve(topic), qos);
    Publisher result;
    result.bind<MsgT>(publisher);
    return result;
  }

  template<class MsgT, class CallbackT, class... Args>
  Subscriber subscribe(
    const std::string & topic,
    const int queue_size,
    CallbackT callback,
    Args... args)
  {
    auto qos = rclcpp::QoS(std::max(1, queue_size));
    auto bound = std::bind(callback, args..., std::placeholders::_1);
    auto subscription = node_->create_subscription<MsgT>(resolve(topic), qos, bound);
    return Subscriber(subscription);
  }

  operator std::shared_ptr<rclcpp::Node>() const { return node_; }

private:
  std::string resolve(const std::string & name) const
  {
    std::string resolved = name;
    while (!resolved.empty() && resolved.front() == '/') {
      resolved.erase(resolved.begin());
    }
    const std::string prefix = global_node_name() + "/";
    if (resolved.compare(0, prefix.size(), prefix) == 0) {
      resolved.erase(0, prefix.size());
    }
    (void)namespace_name_;
    return resolved;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::string namespace_name_;
};

}  // namespace ros

#define ROS_INFO(...) RCLCPP_INFO(::ros::get_logger(), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(::ros::get_logger(), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(::ros::get_logger(), __VA_ARGS__)
#define ROS_FATAL(...) RCLCPP_FATAL(::ros::get_logger(), __VA_ARGS__)
#define ROS_INFO_ONCE(...) RCLCPP_INFO_ONCE(::ros::get_logger(), __VA_ARGS__)
#define ROS_WARN_ONCE(...) RCLCPP_WARN_ONCE(::ros::get_logger(), __VA_ARGS__)
#define ROS_ERROR_ONCE(...) RCLCPP_ERROR_ONCE(::ros::get_logger(), __VA_ARGS__)
#define ROS_INFO_STREAM(msg) do { std::ostringstream _ros_stream; _ros_stream << msg; RCLCPP_INFO(::ros::get_logger(), "%s", _ros_stream.str().c_str()); } while (0)
#define ROS_WARN_STREAM(msg) do { std::ostringstream _ros_stream; _ros_stream << msg; RCLCPP_WARN(::ros::get_logger(), "%s", _ros_stream.str().c_str()); } while (0)
#define ROS_ERROR_STREAM(msg) do { std::ostringstream _ros_stream; _ros_stream << msg; RCLCPP_ERROR(::ros::get_logger(), "%s", _ros_stream.str().c_str()); } while (0)
#define ROS_WARN_THROTTLE(period, ...) RCLCPP_WARN_THROTTLE(::ros::get_logger(), ::ros::get_clock(), static_cast<int>((period) * 1000), __VA_ARGS__)
#define ROS_INFO_THROTTLE(period, ...) RCLCPP_INFO_THROTTLE(::ros::get_logger(), ::ros::get_clock(), static_cast<int>((period) * 1000), __VA_ARGS__)
#define ROS_ERROR_THROTTLE(period, ...) RCLCPP_ERROR_THROTTLE(::ros::get_logger(), ::ros::get_clock(), static_cast<int>((period) * 1000), __VA_ARGS__)
