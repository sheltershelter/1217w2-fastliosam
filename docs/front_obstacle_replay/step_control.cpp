#include "tracking/path_follow.h"

#include <functional>

std::function<void()> makeControlCycle(
    const rclcpp::Node::SharedPtr & node, rclcpp::executors::SingleThreadedExecutor & executor)
{
  auto tracker = std::make_shared<PathFollow>(node);
  return [tracker, &executor]() {
    tracker->BeginCycle();
    executor.spin_some();
    tracker->CallbacksFinished();
    tracker->RefreshParameters();
    const bool tracking = tracker->CallbackFlag() && tracker->ComputeLqrCommand();
    tracker->PubCmd(!tracking);
    tracker->PublishTrackingMetrics();
    tracker->PublishInputTiming();
  };
}
