// Copyright (c) 2026-present Polymath Robotics, Inc. All rights reserved
// Proprietary. Any unauthorized copying, distribution, or modification of this software is strictly prohibited.

#include <memory>

#include "lifecycle_msgs/msg/state.hpp"
#include "loadman_driver/loadman_driver_node.hpp"
#include "rclcpp/rclcpp.hpp"

/// Runs the Loadman driver as a lifecycle node that configures and activates itself on startup.
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<polymath::loadman_driver::LoadmanDriverNode>(rclcpp::NodeOptions());
  if (lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE == node->configure().id()) {
    node->activate();
  } else {
    RCLCPP_WARN(node->get_logger(), "Configuring failed, so the node stays unconfigured");
  }

  rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 1);
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
