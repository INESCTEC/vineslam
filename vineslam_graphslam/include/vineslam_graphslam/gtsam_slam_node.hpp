#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include "graph_optimizer.hpp"
#include "keyframe_manager.hpp"
#include "lidar_processor.hpp"

namespace gtsam_slam
{

class GTSAMSlamNode : public rclcpp::Node
{
public:
  GTSAMSlamNode();
  ~GTSAMSlamNode() = default;

private:
  // Core components
  std::unique_ptr<GraphOptimizer> graph_optimizer_;
  std::unique_ptr<KeyframeManager> keyframe_manager_;

  // ROS2 components
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // Subscribers
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;

  // Publishers
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr optimized_odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr features_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr factor_graph_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr keyframes_poses_pub_;

  // Timer
  rclcpp::TimerBase::SharedPtr optimization_timer_;

  // State variables
  bool initialized_;
  gtsam::Key current_key_;
  gtsam::Pose3 last_keyframe_pose_;
  nav_msgs::msg::Path trajectory_;
  gtsam::Vector3 gps_origin_;

  // Parameters
  double keyframe_distance_threshold_;
  double keyframe_rotation_threshold_;
  double gps_noise_std_;
  double odom_noise_std_;
  std::string base_frame_;
  std::string odom_frame_;
  std::string map_frame_;

  // Callbacks
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void optimizationTimerCallback();

  // Helper functions
  void initializeGraph();
  bool shouldCreateKeyframe(const gtsam::Pose3& current_pose);
  void addKeyframe(const gtsam::Pose3& pose, const rclcpp::Time& timestamp);
  void publishResults();
  void publishTransform(const gtsam::Pose3& pose, const rclcpp::Time& timestamp);
  void publishKeyframeTFs();
  visualization_msgs::msg::MarkerArray createFactorGraphMarkers();
  gtsam::Pose3 geometryMsgToPose3(const geometry_msgs::msg::Pose& pose_msg);
  geometry_msgs::msg::Pose pose3ToGeometryMsg(const gtsam::Pose3& pose);
};

}  // namespace gtsam_slam
