/*****************************************************************************************
功能：订阅目标话题，生成对应的csv文件，用以绘制图像，便于可视化了解数据
*****************************************************************************************/

#include <chrono>
#include <cerrno>
#include <fstream>
#include <memory>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <sys/stat.h>

namespace
{
bool ensure_directory(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  if (::mkdir(path.c_str(), 0755) == 0) {
    return true;
  }
  return errno == EEXIST;
}
}  // namespace

class CsvRecorderNode : public rclcpp::Node
{
public:
  CsvRecorderNode()
  : Node("generate_csv_for_plot")
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Set at startup; restart recorder to change.";
    const auto file_path = declare_parameter<std::string>("output_dir", "/tmp/scout_mini_csv", descriptor);
    const auto command_topic = declare_parameter<std::string>("command_topic", "/cmd_vel", descriptor);
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom_by_imu_gnss", descriptor);
    if (command_topic.empty() || odom_topic.empty() || !ensure_directory(file_path)) {
      throw std::runtime_error("invalid CSV topics or output directory (create its parent first)");
    }

    odom_file_path_ = file_path + "/odom.csv";
    cmd_file_path_ = file_path + "/cmd.csv";

    odom_ofs_.open(odom_file_path_, std::ios::trunc | std::ios::out);
    if (!odom_ofs_.is_open()) {
      throw std::runtime_error("failed to open odom csv file");
    }
    odom_ofs_ << "timestamp,v_x,w_z" << std::endl;

    cmd_ofs_.open(cmd_file_path_, std::ios::trunc | std::ios::out);
    if (!cmd_ofs_.is_open()) {
      throw std::runtime_error("failed to open cmd csv file");
    }
    cmd_ofs_ << "timestamp,v_x,w_z" << std::endl;

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(1),
      std::bind(&CsvRecorderNode::odom_callback, this, std::placeholders::_1));
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      command_topic, rclcpp::QoS(1),
      std::bind(&CsvRecorderNode::cmd_callback, this, std::placeholders::_1));
    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&CsvRecorderNode::timer_callback, this));
  }

  ~CsvRecorderNode() override
  {
    if (odom_ofs_.is_open()) {
      odom_ofs_.close();
    }
    if (cmd_ofs_.is_open()) {
      cmd_ofs_.close();
    }
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    geometry_msgs::msg::TwistStamped twist;
    twist.header.stamp = msg->header.stamp;
    twist.twist.linear.x = msg->twist.twist.linear.x;
    twist.twist.angular.z = msg->twist.twist.angular.z;

    std::lock_guard<std::mutex> lock(odom_mutex_);
    odom_queue_.push(twist);

    static int cnt = 0;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "odom counter: %d !", ++cnt);
  }

  void cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    geometry_msgs::msg::TwistStamped twist;
    twist.header.stamp = this->now();
    twist.twist = *msg;

    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cmd_queue_.push(twist);

    static int cnt = 0;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "cmd counter: %d !", ++cnt);
  }

  void timer_callback()
  {
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (!odom_queue_.empty()) {
        const auto msg = odom_queue_.front();
        odom_queue_.pop();
        odom_ofs_ << rclcpp::Time(msg.header.stamp).seconds() << ','
                      << msg.twist.linear.x << ','
                      << msg.twist.angular.z << std::endl;
      }
    }

    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      if (!cmd_queue_.empty()) {
        const auto msg = cmd_queue_.front();
        cmd_queue_.pop();
        cmd_ofs_ << rclcpp::Time(msg.header.stamp).seconds() << ','
                 << msg.twist.linear.x << ','
                 << msg.twist.angular.z << std::endl;
      }
    }
  }

  std::string odom_file_path_;
  std::string cmd_file_path_;
  std::ofstream odom_ofs_;
  std::ofstream cmd_ofs_;
  std::queue<geometry_msgs::msg::TwistStamped> odom_queue_;
  std::queue<geometry_msgs::msg::TwistStamped> cmd_queue_;
  std::mutex odom_mutex_;
  std::mutex cmd_mutex_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<CsvRecorderNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("generate_csv_for_plot"), "%s", e.what());
    rclcpp::shutdown();
    return -1;
  }

  rclcpp::shutdown();
  return 0;
}
