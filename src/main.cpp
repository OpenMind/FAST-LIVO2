#include "LIVMapper.h"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto mapper = std::make_shared<LIVMapper>();

  // The mapping loop pulls synchronized packages itself, so the callbacks are served
  // by an executor running on its own thread (the ROS 1 code called ros::spinOnce()).
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(mapper);
  std::thread spin_thread([&executor]() { executor.spin(); });

  mapper->run();

  executor.cancel();
  if (spin_thread.joinable()) spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
