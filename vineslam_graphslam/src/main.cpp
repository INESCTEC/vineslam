#include "vineslam_graphslam/gtsam_slam_node.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<gtsam_slam::GTSAMSlamNode>();

  RCLCPP_INFO(node->get_logger(), "Starting GTSAM SLAM Node");

  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}
