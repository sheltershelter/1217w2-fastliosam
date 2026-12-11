#include "common/terrain_cost.hpp"
#include "terrain_footprint.hpp"
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_mppi_controller/critic_function.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/imgproc.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace terrain_mppi
{
class TraversabilityLayer : public nav2_costmap_2d::Layer
{
public:
  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    grid_.reset();
  }

  bool isClearable() override {return false;}

  void updateBounds(double, double, double, double * min_x, double * min_y,
                   double * max_x, double * max_y) override
  {
    // The vehicle-relative scan can replace any cell.
    const auto & map = *layered_costmap_->getCostmap();
    *min_x = std::min(*min_x, map.getOriginX());
    *min_y = std::min(*min_y, map.getOriginY());
    *max_x = std::max(*max_x, map.getOriginX() + map.getSizeInCellsX() * map.getResolution());
    *max_y = std::max(*max_y, map.getOriginY() + map.getSizeInCellsY() * map.getResolution());
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & map, int i0, int j0, int i1, int j1) override
  {
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      scan = grid_;
      current_ = scan && std::chrono::duration<double>(
        std::chrono::steady_clock::now() - received_).count() <= max_age_;
    }
    if (current_) {
      const double age = (clock_->now() - rclcpp::Time(scan->header.stamp, clock_->get_clock_type())).seconds();
      current_ = age >= -0.1 && age <= max_age_;
    }
    for (int j = j0; j < j1; ++j) {
      for (int i = i0; i < i1; ++i) {
        int value = terrain_cost::lethal;
        if (current_) {
          double x, y;
          map.mapToWorld(i, j, x, y);
          const auto & info = scan->info;
          const double col = std::floor((x - info.origin.position.x) / info.resolution);
          const double row = std::floor((y - info.origin.position.y) / info.resolution);
          if (col >= 0 && row >= 0 && col < info.width && row < info.height) {
            value = scan->data[static_cast<std::size_t>(row) * info.width + static_cast<std::size_t>(col)];
          }
        }
        map.setCost(i, j, convert(value));
      }
    }
  }

private:
  static unsigned char convert(int value)
  {
    if (value == terrain_cost::unknown) return nav2_costmap_2d::NO_INFORMATION;
    if (value >= terrain_cost::hard_min) return nav2_costmap_2d::LETHAL_OBSTACLE;
    if (value == 0) return nav2_costmap_2d::FREE_SPACE;
    return 1 + std::lround(251.0 * (value - 1) / (terrain_cost::soft_max - 1));
  }

  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node || layered_costmap_->getGlobalFrameID() != "veh") {
      throw std::runtime_error("The traversability layer uses a Costmap2D in frame veh");
    }
    declareParameter("input_topic", rclcpp::ParameterValue("/grid_cost_map/local_occupancy_grid_map"));
    declareParameter("max_map_age_sec", rclcpp::ParameterValue(0.5));
    node->get_parameter(getFullName("max_map_age_sec"), max_age_);
    if (!std::isfinite(max_age_) || max_age_ <= 0.0) throw std::invalid_argument("Invalid map age");
    const auto topic = node->get_parameter(getFullName("input_topic")).as_string();
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr scan) {
        const auto & info = scan->info;
        const auto & stamp = scan->header.stamp;
        const auto & q = info.origin.orientation;
        const bool valid = scan->header.frame_id == "veh" && (stamp.sec > 0 || stamp.nanosec > 0) &&
          stamp.sec >= 0 && stamp.nanosec < 1000000000 && info.width > 0 && info.height > 0 &&
          std::isfinite(info.resolution) && info.resolution > 0 &&
          std::isfinite(info.origin.position.x + info.origin.position.y) &&
          std::isfinite(q.x + q.y + q.z + q.w) && std::abs(q.x) + std::abs(q.y) + std::abs(q.z) < 1e-6 &&
          std::abs(std::abs(q.w) - 1.0) < 1e-6 &&
          static_cast<uint64_t>(info.width) * info.height == scan->data.size() &&
          std::all_of(scan->data.begin(), scan->data.end(), [](int value) {
            return value >= terrain_cost::unknown && value <= terrain_cost::lethal;
          });
        std::lock_guard<std::mutex> lock(mutex_);
        grid_ = valid ? scan : nullptr;
        received_ = std::chrono::steady_clock::now();
      }, options);
    enabled_ = true;
    current_ = false;
  }

  std::mutex mutex_;
  double max_age_{0.5};
  std::chrono::steady_clock::time_point received_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscription_;
};
}

namespace mppi::critics
{
class SpeedTraversabilityCritic : public CriticFunction
{
public:
  void initialize() override
  {
    const auto get = parameters_handler_->getParamGetter(name_);
    get(path_weight_, "path_cost_weight", 2.0f);
    get(impact_weight_, "impact_cost_weight", 2.0f);
    get(turn_weight_, "turn_cost_weight", 1.0f);
    get(unknown_weight_, "unknown_speed_weight", 40.0f);
    get(unknown_speed_, "unknown_speed_mps", 0.30f);
    get(cruise_, "cruise_speed_mps", 2.0f);
    get(obstacle_weight_, "obstacle_clearance_weight", 8.0f);
    get(obstacle_distance_, "obstacle_clearance_m", 1.8f);
    for (float value : {path_weight_, impact_weight_, turn_weight_, unknown_weight_, unknown_speed_, cruise_,
                       obstacle_weight_, obstacle_distance_}) {
      if (!std::isfinite(value) || value <= 0.0f) throw std::invalid_argument("Invalid terrain critic weight or speed");
    }
    footprint_.configure(costmap_ros_->getRobotFootprint());
  }

  void score(CriticData & data) override
  {
    if (!enabled_ || data.fail_flag) return;
    const auto & trajectory = data.trajectories;
    const int width = costmap_->getSizeInCellsX();
    const int height = costmap_->getSizeInCellsY();
    const auto * data_map = costmap_->getCharMap();
    cv::Mat1b mask(height, width);
    for (int i = 0; i < width * height; ++i) {
      const int value = data_map[i];
      mask.data[i] = value == nav2_costmap_2d::LETHAL_OBSTACLE ||
        value == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ? 0 : 255;
    }
    cv::Mat1f distance;
    cv::distanceTransform(mask, distance, cv::DIST_L2, cv::DIST_MASK_3);
    bool feasible = false;
    for (std::size_t i = 0; i < data.costs.size(); ++i) {
      float sum = 0.0f;
      bool hard = false;
      for (std::size_t k = 0; k < trajectory.x.shape()[1]; ++k) {
        const auto risk = footprint_.evaluate(*costmap_, trajectory.x(i, k), trajectory.y(i, k), trajectory.yaws(i, k));
        if (risk.hard) {
          hard = true;
          break;
        }
        const float v = std::abs(data.state.vx(i, k));
        const float w = std::abs(data.state.wz(i, k));
        const float c = risk.soft / 252.0f;
        const float rate = v / cruise_;
        const float excess = std::max(0.0f, v - unknown_speed_);
        unsigned int mx, my;
        costmap_->worldToMap(trajectory.x(i, k), trajectory.y(i, k), mx, my);
        const float clearance_m = distance(my, mx) * costmap_->getResolution();
        const float proximity = std::max(0.0f, 1.0f - clearance_m / obstacle_distance_);
        sum += c * (path_weight_ + impact_weight_ * rate * rate + turn_weight_ * v * w) +
          obstacle_weight_ * proximity * proximity +
          (risk.unknown ? unknown_weight_ * (excess * excess + 0.05f * rate * rate) : 0.0f);
      }
      if (hard) {
        // A finite sentinel avoids NaNs in Humble's softmax when every sample collides.
        data.costs(i) = 1e8f;
      } else {
        data.costs(i) += sum * data.model_dt;
        feasible = true;
      }
    }
    data.fail_flag = !feasible;
  }

private:
  terrain_mppi::RectangularFootprint footprint_;
  float path_weight_{}, impact_weight_{}, turn_weight_{}, unknown_weight_{}, unknown_speed_{}, cruise_{};
  float obstacle_weight_{}, obstacle_distance_{};
};
}

PLUGINLIB_EXPORT_CLASS(terrain_mppi::TraversabilityLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(mppi::critics::SpeedTraversabilityCritic, mppi::critics::CriticFunction)
