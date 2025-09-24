#include "vineslam_graphslam/gtsam_slam_node.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace gtsam_slam
{

GTSAMSlamNode::GTSAMSlamNode() : Node("gtsam_slam_node"), initialized_(false), current_key_(0)
{
  // Parameters
  declare_parameter("keyframe_distance_threshold", 1.0);
  declare_parameter("keyframe_rotation_threshold", 0.3);
  declare_parameter("gps_noise_std", 2.0);
  declare_parameter("odom_noise_std", 0.1);
  declare_parameter("base_frame", "base_link");
  declare_parameter("odom_frame", "odom");
  declare_parameter("map_frame", "map");

  keyframe_distance_threshold_ = get_parameter("keyframe_distance_threshold").as_double();
  keyframe_rotation_threshold_ = get_parameter("keyframe_rotation_threshold").as_double();
  gps_noise_std_ = get_parameter("gps_noise_std").as_double();
  odom_noise_std_ = get_parameter("odom_noise_std").as_double();
  base_frame_ = get_parameter("base_frame").as_string();
  odom_frame_ = get_parameter("odom_frame").as_string();
  map_frame_ = get_parameter("map_frame").as_string();

  // Initialize components
  graph_optimizer_ = std::make_unique<GraphOptimizer>();
  keyframe_manager_ = std::make_unique<KeyframeManager>();

  // Initialize node variables
  gps_origin_ = gtsam::Vector3(0, 0, 0);

  // TF
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Subscribers
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", 10, std::bind(&GTSAMSlamNode::odomCallback, this, std::placeholders::_1));
  gps_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>("gps/fix", 10, std::bind(&GTSAMSlamNode::gpsCallback, this, std::placeholders::_1));
  lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("lidar/points", 5, std::bind(&GTSAMSlamNode::lidarCallback, this, std::placeholders::_1));

  // Publishers
  optimized_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("optimized_odom", 10);
  trajectory_pub_ = create_publisher<nav_msgs::msg::Path>("trajectory", 10);
  features_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("lidar_features", 5);
  factor_graph_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("factor_graph_markers", 10);
  keyframes_poses_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("keyframe_poses", 10);

  // Timer for periodic optimization
  optimization_timer_ = create_wall_timer(std::chrono::milliseconds(1000), std::bind(&GTSAMSlamNode::optimizationTimerCallback, this));

  // Initialize trajectory message
  trajectory_.header.frame_id = map_frame_;

  RCLCPP_INFO(get_logger(), "GTSAM SLAM Node initialized");
}

void GTSAMSlamNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  gtsam::Pose3 current_pose = geometryMsgToPose3(msg->pose.pose);

  if (gps_origin_ == gtsam::Vector3(0, 0, 0))
  {
    RCLCPP_INFO(this->get_logger(), "Waiting for first GNSS valid pose");
    return;
  }
  if (!initialized_)
  {
    initializeGraph();
    last_keyframe_pose_ = current_pose;
    addKeyframe(current_pose, msg->header.stamp);
    initialized_ = true;
    RCLCPP_INFO(get_logger(), "Graph initialized with first odometry");
    return;
  }

  // Check if we need a new keyframe
  if (shouldCreateKeyframe(current_pose))
  {
    // Add odometry factor between keyframes
    gtsam::Pose3 relative_pose = last_keyframe_pose_.inverse() * current_pose;
    auto odom_noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << odom_noise_std_, odom_noise_std_, odom_noise_std_, odom_noise_std_, odom_noise_std_, odom_noise_std_).finished());
    graph_optimizer_->addOdometryFactor(current_key_, current_key_ + 1, relative_pose, odom_noise);

    addKeyframe(current_pose, msg->header.stamp);
    last_keyframe_pose_ = current_pose;
  }
}

void GTSAMSlamNode::gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  if (gps_origin_ == gtsam::Vector3(0, 0, 0))
  {
    gps_origin_ = gtsam::Vector3(msg->longitude, msg->latitude, msg->altitude);
  }

  if (!initialized_)  // || msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX)
  {
    return;
  }

  // Convert GPS to ENU coordinates (simplified - assumes local tangent plane)
  gtsam::Point3 gps_point(msg->longitude, msg->latitude, msg->altitude);
  auto gps_noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(3) << gps_noise_std_, gps_noise_std_, gps_noise_std_).finished());
  graph_optimizer_->addGPSFactor(current_key_, gps_point, gps_noise);

  // Set has_gps to the current keyframe
  keyframe_manager_->setKeyframeHasGPS(current_key_, true);
}

void GTSAMSlamNode::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
}

void GTSAMSlamNode::optimizationTimerCallback()
{
  if (!initialized_)
  {
    RCLCPP_DEBUG(get_logger(), "System not initialized, skipping update");
    return;
  }

  if (!graph_optimizer_->needsUpdate())
  {
    RCLCPP_DEBUG(get_logger(), "No iSAM2 update needed");
    return;
  }

  // Check if we have at least some keyframes
  if (keyframe_manager_->getNumKeyframes() < 1)
  {
    RCLCPP_DEBUG(get_logger(), "Not enough keyframes for iSAM2 update");
    return;
  }

  RCLCPP_INFO(get_logger(), "Running iSAM2 update...");

  try
  {
    graph_optimizer_->update();
    publishResults();
    RCLCPP_DEBUG(get_logger(), "iSAM2 update completed successfully");
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(get_logger(), "iSAM2 update failed: %s", e.what());
  }
}

void GTSAMSlamNode::initializeGraph()
{
  gtsam::Pose3 initial_pose = gtsam::Pose3::Identity();
  graph_optimizer_->initialize(initial_pose, gps_origin_);
}

bool GTSAMSlamNode::shouldCreateKeyframe(const gtsam::Pose3& current_pose)
{
  return keyframe_manager_->shouldCreateKeyframe(current_pose, last_keyframe_pose_, keyframe_distance_threshold_, keyframe_rotation_threshold_);
}

void GTSAMSlamNode::addKeyframe(const gtsam::Pose3& pose, const rclcpp::Time& timestamp)
{
  current_key_ = keyframe_manager_->addKeyframe(pose, timestamp);

  // Add initial estimate for this keyframe
  // graph_optimizer_->getCurrentEstimate();  // This will add the pose to initial estimate
  graph_optimizer_->addInitialEstimate(current_key_, pose);

  RCLCPP_DEBUG(get_logger(), "Added keyframe %lu", current_key_);
}

void GTSAMSlamNode::publishResults()
{
  if (!initialized_)
    return;

  gtsam::Pose3 optimized_pose = graph_optimizer_->getCurrentPose(current_key_);
  auto now = get_clock()->now();

  // Publish optimized odometry
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = now;
  odom_msg.header.frame_id = map_frame_;
  odom_msg.child_frame_id = base_frame_;
  odom_msg.pose.pose = pose3ToGeometryMsg(optimized_pose);

  // Add covariance (simplified)
  gtsam::Matrix covariance = graph_optimizer_->getCovariance(current_key_);
  for (int i = 0; i < 6; ++i)
  {
    for (int j = 0; j < 6; ++j)
    {
      odom_msg.pose.covariance[i * 6 + j] = covariance(i, j);
    }
  }

  optimized_odom_pub_->publish(odom_msg);

  // Update trajectory
  geometry_msgs::msg::PoseStamped pose_stamped;
  pose_stamped.header = odom_msg.header;
  pose_stamped.pose = odom_msg.pose.pose;
  trajectory_.poses.push_back(pose_stamped);
  trajectory_.header.stamp = now;

  trajectory_pub_->publish(trajectory_);

  // Publish transform
  publishTransform(optimized_pose, now);

  // Keyframes and graph
  publishKeyframeTFs();
  auto graph_markers = createFactorGraphMarkers();
  factor_graph_pub_->publish(graph_markers);
}

void GTSAMSlamNode::publishKeyframeTFs()
{
  auto all_keys = keyframe_manager_->getAllKeys();
  auto now = get_clock()->now();

  // Publish individual TFs for each keyframe
  for (auto key : all_keys)
  {
    try
    {
      gtsam::Pose3 pose = graph_optimizer_->getCurrentPose(key);

      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = now;
      tf_msg.header.frame_id = map_frame_;
      tf_msg.child_frame_id = "keyframe_" + std::to_string(key);

      // Convert GTSAM pose to transform
      gtsam::Point3 translation = pose.translation();
      gtsam::Quaternion rotation = pose.rotation().toQuaternion();

      tf_msg.transform.translation.x = translation.x();
      tf_msg.transform.translation.y = translation.y();
      tf_msg.transform.translation.z = translation.z();

      tf_msg.transform.rotation.x = rotation.x();
      tf_msg.transform.rotation.y = rotation.y();
      tf_msg.transform.rotation.z = rotation.z();
      tf_msg.transform.rotation.w = rotation.w();

      tf_broadcaster_->sendTransform(tf_msg);
    }
    catch (const std::exception& e)
    {
      RCLCPP_DEBUG(get_logger(), "Could not get pose for keyframe %lu: %s", key, e.what());
    }
  }

  // Also publish all keyframes as PoseArray for easy visualization
  geometry_msgs::msg::PoseArray pose_array;
  pose_array.header.stamp = now;
  pose_array.header.frame_id = map_frame_;

  for (auto key : all_keys)
  {
    try
    {
      gtsam::Pose3 pose = graph_optimizer_->getCurrentPose(key);
      geometry_msgs::msg::Pose pose_msg = pose3ToGeometryMsg(pose);
      pose_array.poses.push_back(pose_msg);
    }
    catch (const std::exception& e)
    {
      // Skip keyframes that haven't been optimized yet
      continue;
    }
  }

  keyframes_poses_pub_->publish(pose_array);

  RCLCPP_DEBUG(get_logger(), "Published TFs and poses for %zu keyframes", all_keys.size());
}

void GTSAMSlamNode::publishTransform(const gtsam::Pose3& pose, const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = timestamp;
  transform_msg.header.frame_id = map_frame_;
  transform_msg.child_frame_id = base_frame_;

  // Convert pose to transform
  gtsam::Point3 translation = pose.translation();
  gtsam::Quaternion rotation = pose.rotation().toQuaternion();

  transform_msg.transform.translation.x = translation.x();
  transform_msg.transform.translation.y = translation.y();
  transform_msg.transform.translation.z = translation.z();

  transform_msg.transform.rotation.x = rotation.x();
  transform_msg.transform.rotation.y = rotation.y();
  transform_msg.transform.rotation.z = rotation.z();
  transform_msg.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_msg);
}

gtsam::Pose3 GTSAMSlamNode::geometryMsgToPose3(const geometry_msgs::msg::Pose& pose_msg)
{
  gtsam::Point3 translation(pose_msg.position.x, pose_msg.position.y, pose_msg.position.z);
  gtsam::Quaternion rotation(pose_msg.orientation.w, pose_msg.orientation.x, pose_msg.orientation.y, pose_msg.orientation.z);
  return gtsam::Pose3(gtsam::Rot3(rotation), translation);
}

geometry_msgs::msg::Pose GTSAMSlamNode::pose3ToGeometryMsg(const gtsam::Pose3& pose)
{
  geometry_msgs::msg::Pose pose_msg;

  gtsam::Point3 translation = pose.translation();
  pose_msg.position.x = translation.x();
  pose_msg.position.y = translation.y();
  pose_msg.position.z = translation.z();

  gtsam::Quaternion rotation = pose.rotation().toQuaternion();
  pose_msg.orientation.x = rotation.x();
  pose_msg.orientation.y = rotation.y();
  pose_msg.orientation.z = rotation.z();
  pose_msg.orientation.w = rotation.w();

  return pose_msg;
}

visualization_msgs::msg::MarkerArray GTSAMSlamNode::createFactorGraphMarkers()
{
  visualization_msgs::msg::MarkerArray markers;
  auto now = get_clock()->now();
  auto all_keys = keyframe_manager_->getAllKeys();

  int marker_id = 0;

  // Clear previous markers
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.header.frame_id = map_frame_;
  clear_marker.header.stamp = now;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear_marker);
  marker_id++;

  // 1. KEYFRAMES as spheres
  for (auto key : all_keys)
  {
    try
    {
      gtsam::Pose3 pose = graph_optimizer_->getCurrentPose(key);

      visualization_msgs::msg::Marker keyframe_marker;
      keyframe_marker.header.frame_id = map_frame_;
      keyframe_marker.header.stamp = now;
      keyframe_marker.ns = "keyframes";
      keyframe_marker.id = marker_id++;
      keyframe_marker.type = visualization_msgs::msg::Marker::SPHERE;
      keyframe_marker.action = visualization_msgs::msg::Marker::ADD;

      // Position
      keyframe_marker.pose.position.x = pose.x();
      keyframe_marker.pose.position.y = pose.y();
      keyframe_marker.pose.position.z = pose.z();
      keyframe_marker.pose.orientation.w = 1.0;

      // Size
      keyframe_marker.scale.x = 0.1;
      keyframe_marker.scale.y = 0.1;
      keyframe_marker.scale.z = 0.1;

      // Color: Blue for keyframes
      keyframe_marker.color.r = 0.0;
      keyframe_marker.color.g = 0.5;
      keyframe_marker.color.b = 1.0;
      keyframe_marker.color.a = 0.8;

      // Lifetime
      keyframe_marker.lifetime = rclcpp::Duration::from_seconds(5.0);

      markers.markers.push_back(keyframe_marker);

      // Add text label for keyframe number
      visualization_msgs::msg::Marker text_marker;
      text_marker.header = keyframe_marker.header;
      text_marker.ns = "keyframe_labels";
      text_marker.id = marker_id++;
      text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text_marker.action = visualization_msgs::msg::Marker::ADD;

      text_marker.pose = keyframe_marker.pose;
      text_marker.pose.position.z += 0.5;  // Offset above keyframe

      text_marker.scale.z = 0.2;  // Text size
      text_marker.color.r = 1.0;
      text_marker.color.g = 1.0;
      text_marker.color.b = 1.0;
      text_marker.color.a = 1.0;
      text_marker.text = std::to_string(key);
      text_marker.lifetime = rclcpp::Duration::from_seconds(5.0);

      markers.markers.push_back(text_marker);
    }
    catch (const std::exception& e)
    {
      continue;  // Skip keyframes without poses
    }
  }

  // 2. ODOMETRY FACTORS as blue lines between consecutive keyframes
  for (size_t i = 0; i < all_keys.size() - 1; ++i)
  {
    try
    {
      gtsam::Pose3 pose1 = graph_optimizer_->getCurrentPose(all_keys[i]);
      gtsam::Pose3 pose2 = graph_optimizer_->getCurrentPose(all_keys[i + 1]);

      visualization_msgs::msg::Marker odom_marker;
      odom_marker.header.frame_id = map_frame_;
      odom_marker.header.stamp = now;
      odom_marker.ns = "odometry_factors";
      odom_marker.id = marker_id++;
      odom_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      odom_marker.action = visualization_msgs::msg::Marker::ADD;

      // Line points
      geometry_msgs::msg::Point p1, p2;
      p1.x = pose1.x();
      p1.y = pose1.y();
      p1.z = pose1.z();
      p2.x = pose2.x();
      p2.y = pose2.y();
      p2.z = pose2.z();
      odom_marker.points.push_back(p1);
      odom_marker.points.push_back(p2);

      // Line properties
      odom_marker.scale.x = 0.05;  // Line width
      odom_marker.color.r = 0.0;
      odom_marker.color.g = 0.0;
      odom_marker.color.b = 1.0;  // Blue for odometry
      odom_marker.color.a = 0.6;
      odom_marker.lifetime = rclcpp::Duration::from_seconds(5.0);

      markers.markers.push_back(odom_marker);
    }
    catch (const std::exception& e)
    {
      continue;
    }
  }

  // 3. GPS FACTORS as green arrows pointing down
  for (auto key : all_keys)
  {
    try
    {
      // Check if this keyframe has GPS data
      KeyframeData keyframe = keyframe_manager_->getKeyframe(key);
      if (keyframe.has_gps)
      {  // You'll need to set this flag when adding GPS factors
        gtsam::Pose3 pose = graph_optimizer_->getCurrentPose(key);

        visualization_msgs::msg::Marker gps_marker;
        gps_marker.header.frame_id = map_frame_;
        gps_marker.header.stamp = now;
        gps_marker.ns = "gps_factors";
        gps_marker.id = marker_id++;
        gps_marker.type = visualization_msgs::msg::Marker::ARROW;
        gps_marker.action = visualization_msgs::msg::Marker::ADD;

        // Position above keyframe
        gps_marker.pose.position.x = pose.x();
        gps_marker.pose.position.y = pose.y();
        gps_marker.pose.position.z = pose.z() + 2.0;  // 2m above

        // Pointing down
        gps_marker.pose.orientation.x = 1.0;
        gps_marker.pose.orientation.y = 0.0;
        gps_marker.pose.orientation.z = 0.0;
        gps_marker.pose.orientation.w = 0.0;

        // Arrow size
        gps_marker.scale.x = 1.5;  // Length
        gps_marker.scale.y = 0.2;  // Shaft diameter
        gps_marker.scale.z = 0.3;  // Head diameter

        // Green color for GPS
        gps_marker.color.r = 0.0;
        gps_marker.color.g = 1.0;
        gps_marker.color.b = 0.0;
        gps_marker.color.a = 0.7;
        gps_marker.lifetime = rclcpp::Duration::from_seconds(5.0);

        markers.markers.push_back(gps_marker);
      }
    }
    catch (const std::exception& e)
    {
      continue;
    }
  }

  // 4. GRAPH STATISTICS as text
  visualization_msgs::msg::Marker stats_marker;
  stats_marker.header.frame_id = map_frame_;
  stats_marker.header.stamp = now;
  stats_marker.ns = "graph_stats";
  stats_marker.id = marker_id++;
  stats_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  stats_marker.action = visualization_msgs::msg::Marker::ADD;

  // Position in top-left of view
  stats_marker.pose.position.x = 0.0;
  stats_marker.pose.position.y = 0.0;
  stats_marker.pose.position.z = 5.0;
  stats_marker.pose.orientation.w = 1.0;

  stats_marker.scale.z = 0.5;  // Text size
  stats_marker.color.r = 1.0;
  stats_marker.color.g = 1.0;
  stats_marker.color.b = 0.0;  // Yellow text
  stats_marker.color.a = 1.0;

  // Graph statistics
  std::ostringstream stats_stream;
  stats_stream << "iSAM2 Graph Stats:\n";
  stats_stream << "Keyframes: " << all_keys.size() << "\n";
  stats_stream << "Factors: " << graph_optimizer_->getGraphSize() << "\n";
  stats_stream << "Current Key: " << current_key_;

  stats_marker.text = stats_stream.str();
  stats_marker.lifetime = rclcpp::Duration::from_seconds(5.0);

  markers.markers.push_back(stats_marker);

  RCLCPP_DEBUG(get_logger(), "Created %zu visualization markers", markers.markers.size());

  return markers;
}

}  // namespace gtsam_slam
