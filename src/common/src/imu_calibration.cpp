/*********************************************************
功能：消除imu安装误差，完成imu标定，获得一个变换矩阵与比例矩阵
**********************************************************/

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <yaml-cpp/yaml.h>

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

double get_sum(const std::vector<double> & values)
{
  double sum = 0.0;
  for (double value : values) {
    sum += value;
  }
  return sum;
}

Eigen::Vector3d calculate_rot_axis(
  const Eigen::Vector3d & vector_before,
  const Eigen::Vector3d & vector_after)
{
  return {
    vector_before.y() * vector_after.z() - vector_before.z() * vector_after.y(),
    vector_before.z() * vector_after.x() - vector_before.x() * vector_after.z(),
    vector_before.x() * vector_after.y() - vector_before.y() * vector_after.x()};
}

double calculate_angle(const Eigen::Vector3d & vector_before, const Eigen::Vector3d & vector_after)
{
  const double ab = vector_before.dot(vector_after);
  const double a1 = vector_before.norm();
  const double b1 = vector_after.norm();
  double cosr = ab / a1 / b1;
  cosr = std::max(-1.0, std::min(1.0, cosr));
  return std::acos(cosr);
}

void rotation_matrix(
  const Eigen::Vector3d & vector_before,
  const Eigen::Vector3d & vector_after,
  Eigen::Matrix3d & rot_matrix)
{
  const Eigen::Vector3d axis = calculate_rot_axis(vector_before, vector_after);
  const double angle = calculate_angle(vector_before, vector_after);
  if (axis.norm() < 1e-8 || std::abs(angle) < 1e-8) {
    rot_matrix.setIdentity();
    return;
  }
  const Eigen::AngleAxisd rotation_vector(angle, axis.normalized());
  rot_matrix = rotation_vector.toRotationMatrix();
}

class ImuCalibrationNode : public rclcpp::Node
{
public:
  ImuCalibrationNode()
  : Node("imu_calibration")
  {
    imu_topic_name_ = declare_parameter<std::string>("imu_topic_name", "/imu/raw_data");
    point_num_ = declare_parameter<int>("point_num", 12000);
    gravity_ = declare_parameter<double>("gravity", 9.81);

    sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_name_, rclcpp::SensorDataQoS(),
      std::bind(&ImuCalibrationNode::imu_callback, this, std::placeholders::_1));
  }

private:
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (finished_) {
      return;
    }

    if (static_cast<int>(acc_x_.size()) < point_num_) {
      acc_x_.push_back(msg->linear_acceleration.x);
      acc_y_.push_back(msg->linear_acceleration.y);
      acc_z_.push_back(msg->linear_acceleration.z);
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 60000, "imu calibration: %zu / %d",
      acc_x_.size(), point_num_);

    if (static_cast<int>(acc_x_.size()) < point_num_ ||
      static_cast<int>(acc_y_.size()) < point_num_ ||
      static_cast<int>(acc_z_.size()) < point_num_)
    {
      return;
    }

    const double acc_x_mean = get_sum(acc_x_) / acc_x_.size();
    const double acc_y_mean = get_sum(acc_y_) / acc_y_.size();
    const double acc_z_mean = get_sum(acc_z_) / acc_z_.size();

    const double acc_scale = gravity_ /
      std::sqrt(std::pow(acc_x_mean, 2) + std::pow(acc_y_mean, 2) + std::pow(acc_z_mean, 2));

    const Eigen::Vector3d vector_before(
      acc_x_mean * acc_scale, acc_y_mean * acc_scale, acc_z_mean * acc_scale);
    const Eigen::Vector3d vector_after(0.0, 0.0, gravity_);

    Eigen::Matrix3d rot_matrix;
    rotation_matrix(vector_before, vector_after, rot_matrix);

    const std::string config_dir =
      ament_index_cpp::get_package_share_directory("can_unpack") + "/config";
    ensure_directory(config_dir);
    const std::string save_path = config_dir + "/imu.yaml";

    YAML::Node out;
    out["name"] = "imu_calibration_config";
    out["acceleration_scale"] = acc_scale;
    YAML::Node rotation_matrix_node;
    for (int i = 0; i < rot_matrix.rows(); ++i) {
      for (int j = 0; j < rot_matrix.cols(); ++j) {
        rotation_matrix_node.push_back(rot_matrix(i, j));
      }
    }
    out["rotation_matrix"] = rotation_matrix_node;

    std::ofstream fout(save_path, std::ios::trunc);
    if (fout.is_open()) {
      fout << out << std::endl;
      RCLCPP_INFO(get_logger(), "imu calibration result has saved to %s", save_path.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "fail to save imu calibration result: %s", save_path.c_str());
    }

    finished_ = true;
    rclcpp::shutdown();
  }

  std::string imu_topic_name_;
  int point_num_{12000};
  double gravity_{9.81};
  std::vector<double> acc_x_;
  std::vector<double> acc_y_;
  std::vector<double> acc_z_;
  bool finished_{false};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};
}  // namespace

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ImuCalibrationNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
