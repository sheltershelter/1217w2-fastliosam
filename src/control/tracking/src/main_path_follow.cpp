#include "tracking/path_follow.h"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("path_follow");
  PathFollow path_follow(node);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  rclcpp::Rate loop_rate(path_follow.RATE);
  while (rclcpp::ok())
  {
    path_follow.BeginCycle();
    executor.spin_some();
    path_follow.CallbacksFinished();
    path_follow.RefreshParameters();

    const bool tracking = path_follow.CallbackFlag() && path_follow.ComputeLqrCommand();
    path_follow.PubCmd(!tracking);
    path_follow.PublishTrackingMetrics();
    path_follow.PublishInputTiming();

    loop_rate.sleep();
  }

  path_follow.PubCmd(true);
  rclcpp::shutdown();
  return 0;
}
