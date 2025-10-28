/**
 * @file vineslam_lidar_odometry_icp.cpp
 * @brief ROS2 node implementation for LiDAR scan-to-scan odometry using ICP
 *
 * This node implements ICP-based odometry estimation, providing frame-to-frame
 * motion estimates from LiDAR features using the template-based ICP class.
 */

#include <vineslam_ros/vineslam_lidar_odometry.h>

#include <chrono>
#include <sstream>
#include <iomanip>

namespace vineslam_ros
{

VineSLAMLidarOdometryICP::VineSLAMLidarOdometryICP(const rclcpp::NodeOptions& node_options) : rclcpp::Node("vineslam_lidar_odometry_icp", node_options)
{
  RCLCPP_INFO(this->get_logger(), "============================================");
  RCLCPP_INFO(this->get_logger(), "  VineSLAM LiDAR Odometry - ICP Version");
  RCLCPP_INFO(this->get_logger(), "============================================");

  loadParameters();
  initializeCore();
  initializeRosInterface();

  RCLCPP_INFO(this->get_logger(), "Initialization complete");
  RCLCPP_INFO(this->get_logger(), "Waiting for corner and planar features...");
}

void VineSLAMLidarOdometryICP::loadParameters()
{
  RCLCPP_INFO(this->get_logger(), "Loading ICP odometry parameters...");

  // Frame IDs
  this->declare_parameter("odom_frame_id", odom_frame_id_);
  this->get_parameter("odom_frame_id", odom_frame_id_);

  this->declare_parameter("base_frame_id", base_frame_id_);
  this->get_parameter("base_frame_id", base_frame_id_);

  this->declare_parameter("lidar_frame_id", lidar_frame_id_);
  this->get_parameter("lidar_frame_id", lidar_frame_id_);

  this->declare_parameter("publish_tf", publish_tf_);
  this->get_parameter("publish_tf", publish_tf_);

  // ICP parameters
  this->declare_parameter("max_icp_iterations", config_.max_icp_iterations_);
  this->get_parameter("max_icp_iterations", config_.max_icp_iterations_);

  this->declare_parameter("icp_tolerance", config_.icp_tolerance_);
  this->get_parameter("icp_tolerance", config_.icp_tolerance_);

  this->declare_parameter("icp_distance_threshold", config_.icp_distance_threshold_);
  this->get_parameter("icp_distance_threshold", config_.icp_distance_threshold_);

  this->declare_parameter("reject_outliers", config_.reject_outliers_);
  this->get_parameter("reject_outliers", config_.reject_outliers_);

  // Feature selection
  this->declare_parameter("use_corners", config_.use_corners_);
  this->get_parameter("use_corners", config_.use_corners_);

  this->declare_parameter("use_planars", config_.use_planars_);
  this->get_parameter("use_planars", config_.use_planars_);

  // Map parameters
  this->declare_parameter("map_resolution", config_.map_resolution_);
  this->get_parameter("map_resolution", config_.map_resolution_);

  this->declare_parameter("map_max_range", config_.map_max_range_);
  this->get_parameter("map_max_range", config_.map_max_range_);

  // Motion model
  this->declare_parameter("use_constant_velocity", config_.use_constant_velocity_);
  this->get_parameter("use_constant_velocity", config_.use_constant_velocity_);

  RCLCPP_INFO(this->get_logger(), "Parameters loaded:");
  RCLCPP_INFO(this->get_logger(), "  ICP iterations: %d, tolerance: %.6f", config_.max_icp_iterations_, config_.icp_tolerance_);
  RCLCPP_INFO(this->get_logger(), "  Distance threshold: %.2f m", config_.icp_distance_threshold_);
  RCLCPP_INFO(this->get_logger(), "  Use corners: %s, Use planars: %s", config_.use_corners_ ? "yes" : "no", config_.use_planars_ ? "yes" : "no");
}

void VineSLAMLidarOdometryICP::initializeCore()
{
  // Initialize ICP instances
  icp_corners_ = std::make_unique<vineslam_core::ICP<vineslam_core::Corner>>();
  icp_corners_->setMaxIterations(config_.max_icp_iterations_);
  icp_corners_->setTolerance(config_.icp_tolerance_);
  icp_corners_->setThreshold(config_.icp_distance_threshold_);
  icp_corners_->setRejectOutliersFlag(config_.reject_outliers_);

  icp_planars_ = std::make_unique<vineslam_core::ICP<vineslam_core::Planar>>();
  icp_planars_->setMaxIterations(config_.max_icp_iterations_);
  icp_planars_->setTolerance(config_.icp_tolerance_);
  icp_planars_->setThreshold(config_.icp_distance_threshold_);
  icp_planars_->setRejectOutliersFlag(config_.reject_outliers_);

  // Initialize occupancy maps for feature storage
  vineslam_core::Parameters map_params;
  map_params.gridmap_origin_x_ = -25.0f;
  map_params.gridmap_origin_y_ = -25.0f;
  map_params.gridmap_origin_z_ = -1.0f;
  map_params.gridmap_resolution_ = 0.25f;
  map_params.gridmap_width_ = 25.0f;
  map_params.gridmap_lenght_ = 25.0f;
  map_params.gridmap_height_ = 5.0f;

  corner_map_ = std::make_unique<vineslam_core::OccupancyMap>(map_params, vineslam_core::Pose(), 1, 1, 1);
  planar_map_ = std::make_unique<vineslam_core::OccupancyMap>(map_params, vineslam_core::Pose(), 1, 1, 1);

  // Initialize pose at identity
  accumulated_pose_ = vineslam_core::Pose();
  previous_pose_ = vineslam_core::Pose();
  velocity_ = vineslam_core::Pose();

  RCLCPP_INFO(this->get_logger(), "ICP odometry core initialized");
}

void VineSLAMLidarOdometryICP::initializeRosInterface()
{
  // Create subscribers
  corners_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/corners", 10, std::bind(&VineSLAMLidarOdometryICP::cornersCallback, this, std::placeholders::_1));

  planars_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/ground_plane", 10, std::bind(&VineSLAMLidarOdometryICP::planarsCallback, this, std::placeholders::_1));

  // Create publishers
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("vineslam/lidar_odom", 10);
  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("vineslam/lidar_odom/pose", 10);
  stats_pub_ = this->create_publisher<std_msgs::msg::String>("vineslam/lidar_odom/stats", 10);

  // Create TF broadcaster
  if (publish_tf_)
  {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  RCLCPP_INFO(this->get_logger(), "ROS2 interface initialized");
}

// ============================================================================
// Callback Methods
// ============================================================================

void VineSLAMLidarOdometryICP::cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToCorners(msg, current_corners_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert corners point cloud");
    return;
  }

  latest_corners_time_ = msg->header.stamp;
  has_corners_ = true;

  tryProcessOdometry();
}

void VineSLAMLidarOdometryICP::planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToPlanars(msg, current_planars_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars point cloud");
    return;
  }

  latest_planars_time_ = msg->header.stamp;
  has_planars_ = true;

  tryProcessOdometry();
}

// ============================================================================
// Processing Methods
// ============================================================================

void VineSLAMLidarOdometryICP::tryProcessOdometry()
{
  // Check if we have the required features
  bool ready = false;
  if (config_.use_corners_ && config_.use_planars_)
  {
    ready = has_corners_ && has_planars_;
  }
  else if (config_.use_corners_)
  {
    ready = has_corners_;
  }
  else if (config_.use_planars_)
  {
    ready = has_planars_;
  }

  if (!ready)
    return;

  // Check timestamp synchronization if using both
  if (config_.use_corners_ && config_.use_planars_)
  {
    double time_diff = std::abs((latest_corners_time_ - latest_planars_time_).seconds());
    if (time_diff > 0.05)  // 50ms threshold
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Feature timestamps not synchronized: %.3fs difference", time_diff);
      return;
    }
  }

  processOdometry();
}

void VineSLAMLidarOdometryICP::processOdometry()
{
  auto start_time = std::chrono::high_resolution_clock::now();

  // Get timestamp (use the most recent)
  rclcpp::Time timestamp = (latest_corners_time_ > latest_planars_time_) ? latest_corners_time_ : latest_planars_time_;

  total_frames_++;

  if (first_frame_)
  {
    // Store first frame features as target
    updateTargetMaps();

    // Reset flags
    has_corners_ = false;
    has_planars_ = false;

    RCLCPP_INFO(this->get_logger(), "First frame stored (%zu corners, %zu planars)", current_corners_.size(), current_planars_.size());
    return;
  }

  // Predict initial transformation using constant velocity model
  vineslam_core::Tf initial_guess;
  if (config_.use_constant_velocity_ && total_frames_ > 2)
  {
    // Use velocity estimate
    std::array<float, 9> R_vel;
    velocity_.toRotMatrix(R_vel);
    std::array<float, 3> t_vel = { velocity_.x_, velocity_.y_, velocity_.z_ };
    initial_guess = vineslam_core::Tf(R_vel, t_vel);
  }
  else
  {
    // Identity transformation
    std::array<float, 9> R_id = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    std::array<float, 3> t_id = { 0, 0, 0 };
    initial_guess = vineslam_core::Tf(R_id, t_id);
  }

  // Run ICP alignment
  vineslam_core::Tf combined_transform;
  float total_rms = 0.0f;
  int num_alignments = 0;
  bool success = false;

  // Align corners
  if (config_.use_corners_ && !current_corners_.empty() && !previous_corners_.empty())
  {
    icp_corners_->setInputTarget(corner_map_.get());
    icp_corners_->setInputSource(current_corners_);

    float corner_rms;
    std::vector<vineslam_core::Corner> aligned_corners;

    if (icp_corners_->align(initial_guess, corner_rms, aligned_corners))
    {
      vineslam_core::Tf corner_tf;
      icp_corners_->getTransform(corner_tf);
      combined_transform = corner_tf;
      total_rms += corner_rms;
      num_alignments++;
      success = true;

      RCLCPP_DEBUG(this->get_logger(), "Corner ICP: RMS=%.4f", corner_rms);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Corner ICP failed");
    }
  }

  // Align planars
  if (config_.use_planars_ && !current_planars_.empty() && !previous_planars_.empty())
  {
    icp_planars_->setInputTarget(planar_map_.get());
    icp_planars_->setInputSource(current_planars_);

    // Use corner result as initial guess if available
    vineslam_core::Tf planar_guess = (num_alignments > 0) ? combined_transform : initial_guess;

    float planar_rms;
    std::vector<vineslam_core::Planar> aligned_planars;

    if (icp_planars_->align(planar_guess, planar_rms, aligned_planars))
    {
      vineslam_core::Tf planar_tf;
      icp_planars_->getTransform(planar_tf);

      if (num_alignments > 0)
      {
        // Average the transformations (simple approach)
        // In practice, you might want a more sophisticated fusion
        combined_transform = planar_tf;  // For now, use planar result
      }
      else
      {
        combined_transform = planar_tf;
      }

      total_rms += planar_rms;
      num_alignments++;
      success = true;

      RCLCPP_DEBUG(this->get_logger(), "Planar ICP: RMS=%.4f", planar_rms);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Planar ICP failed");
    }
  }

  // Compute average RMS
  float avg_rms = (num_alignments > 0) ? (total_rms / num_alignments) : 0.0f;

  // Update timing
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  double processing_time = duration.count() / 1000.0;

  if (success)
  {
    // Extract incremental pose
    vineslam_core::Pose incremental_pose(combined_transform.R_array_, combined_transform.t_array_);

    // Update accumulated pose (compose transformations)
    std::array<float, 9> R_acc;
    accumulated_pose_.toRotMatrix(R_acc);
    std::array<float, 3> t_acc = { accumulated_pose_.x_, accumulated_pose_.y_, accumulated_pose_.z_ };
    vineslam_core::Tf tf_acc(R_acc, t_acc);

    vineslam_core::Tf new_accumulated = tf_acc * combined_transform;
    accumulated_pose_ = vineslam_core::Pose(new_accumulated.R_array_, new_accumulated.t_array_);

    // Update velocity estimate
    velocity_ = incremental_pose;

    // Update statistics
    successful_frames_++;
    double alpha = (successful_frames_ > 100) ? 0.01 : (1.0 / successful_frames_);
    avg_rms_error_ = (1.0 - alpha) * avg_rms_error_ + alpha * avg_rms;
    avg_processing_time_ms_ = (1.0 - alpha) * avg_processing_time_ms_ + alpha * processing_time;

    // Publish results
    publishOdometry(accumulated_pose_, timestamp);
    publishPose(accumulated_pose_, timestamp);

    if (publish_tf_)
    {
      publishTransform(accumulated_pose_, timestamp);
    }

    // Publish stats periodically
    if (total_frames_ % 10 == 0)
    {
      publishStats();
    }

    // Update target maps with current features
    updateTargetMaps();

    RCLCPP_INFO(this->get_logger(), "Frame %zu: dx=%.3f, dy=%.3f, dyaw=%.2f° | RMS=%.4f | Time=%.1fms", total_frames_, incremental_pose.x_, incremental_pose.y_, incremental_pose.Y_ * 180.0 / M_PI, avg_rms, processing_time);
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "Odometry computation failed for frame %zu", total_frames_);
  }

  // Reset feature flags
  has_corners_ = false;
  has_planars_ = false;
}

void VineSLAMLidarOdometryICP::updateTargetMaps()
{
  // Clear existing maps (fast - reuses allocated memory)
  corner_map_->clear();
  planar_map_->clear();

  // Insert current features into maps using directInsert for speed
  for (const auto& corner : current_corners_)
  {
    corner_map_->directInsert(corner);
  }

  for (const auto& planar : current_planars_)
  {
    planar_map_->directInsert(planar);
  }

  // Store as previous features
  previous_corners_ = current_corners_;
  previous_planars_ = current_planars_;

  first_frame_ = false;
}

// ============================================================================
// Publishing Methods
// ============================================================================

void VineSLAMLidarOdometryICP::publishOdometry(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp)
{
  nav_msgs::msg::Odometry odom_msg;

  odom_msg.header.stamp = timestamp;
  odom_msg.header.frame_id = odom_frame_id_;
  odom_msg.child_frame_id = base_frame_id_;

  odom_msg.pose.pose = poseToGeometryMsg(pose);

  // Simple covariance based on RMS error
  float pos_var = std::max(0.01f, static_cast<float>(avg_rms_error_ * avg_rms_error_));
  float rot_var = pos_var * 0.1f;

  odom_msg.pose.covariance[0] = pos_var;   // x
  odom_msg.pose.covariance[7] = pos_var;   // y
  odom_msg.pose.covariance[14] = pos_var;  // z
  odom_msg.pose.covariance[21] = rot_var;  // roll
  odom_msg.pose.covariance[28] = rot_var;  // pitch
  odom_msg.pose.covariance[35] = rot_var;  // yaw

  odom_pub_->publish(odom_msg);
}

void VineSLAMLidarOdometryICP::publishPose(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::PoseStamped pose_msg;

  pose_msg.header.stamp = timestamp;
  pose_msg.header.frame_id = odom_frame_id_;
  pose_msg.pose = poseToGeometryMsg(pose);

  pose_pub_->publish(pose_msg);
}

void VineSLAMLidarOdometryICP::publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;

  transform_msg.header.stamp = timestamp;
  transform_msg.header.frame_id = base_frame_id_;
  transform_msg.child_frame_id = odom_frame_id_;

  // Create inverse transform (base_link -> odom)
  std::array<float, 9> rotation_matrix;
  pose.toRotMatrix(rotation_matrix);
  vineslam_core::Tf pose_transform(rotation_matrix, { pose.x_, pose.y_, pose.z_ });
  vineslam_core::Tf inverse_transform = pose_transform.inverse();

  transform_msg.transform.translation.x = inverse_transform.t_array_[0];
  transform_msg.transform.translation.y = inverse_transform.t_array_[1];
  transform_msg.transform.translation.z = inverse_transform.t_array_[2];

  vineslam_core::Pose inverse_pose(inverse_transform.R_array_, inverse_transform.t_array_);
  tf2::Quaternion quat;
  quat.setRPY(inverse_pose.R_, inverse_pose.P_, inverse_pose.Y_);
  transform_msg.transform.rotation = tf2::toMsg(quat);

  tf_broadcaster_->sendTransform(transform_msg);
}

void VineSLAMLidarOdometryICP::publishStats()
{
  std::ostringstream json;
  json << std::fixed << std::setprecision(3);
  json << "{";
  json << "\"total_frames\":" << total_frames_ << ",";
  json << "\"successful_frames\":" << successful_frames_ << ",";
  json << "\"failed_frames\":" << (total_frames_ - successful_frames_) << ",";
  json << "\"success_rate\":" << (total_frames_ > 0 ? (double)successful_frames_ / total_frames_ : 0.0) << ",";
  json << "\"avg_rms_error\":" << avg_rms_error_ << ",";
  json << "\"avg_processing_time_ms\":" << avg_processing_time_ms_ << ",";
  json << "\"current_corners\":" << current_corners_.size() << ",";
  json << "\"current_planars\":" << current_planars_.size();
  json << "}";

  std_msgs::msg::String stats_msg;
  stats_msg.data = json.str();
  stats_pub_->publish(stats_msg);
}

// ============================================================================
// Utility Methods
// ============================================================================

bool VineSLAMLidarOdometryICP::pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners)
{
  try
  {
    corners.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_intensity(*msg, "intensity");

    int corner_id = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++iter_intensity, ++corner_id)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        vineslam_core::Point point(*iter_x, *iter_y, *iter_z, *iter_intensity);
        corners.emplace_back(point, 0, corner_id);
      }
    }

    return !corners.empty();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting corners: %s", e.what());
    return false;
  }
}

bool VineSLAMLidarOdometryICP::pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars)
{
  try
  {
    planars.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    int planar_id = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++planar_id)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        vineslam_core::Point point(*iter_x, *iter_y, *iter_z);
        planars.emplace_back(point, 0, planar_id);
      }
    }

    return !planars.empty();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting planars: %s", e.what());
    return false;
  }
}

geometry_msgs::msg::Pose VineSLAMLidarOdometryICP::poseToGeometryMsg(const vineslam_core::Pose& pose)
{
  geometry_msgs::msg::Pose pose_msg;

  pose_msg.position.x = pose.x_;
  pose_msg.position.y = pose.y_;
  pose_msg.position.z = pose.z_;

  tf2::Quaternion quat;
  quat.setRPY(pose.R_, pose.P_, pose.Y_);
  pose_msg.orientation = tf2::toMsg(quat);

  return pose_msg;
}

}  // namespace vineslam_ros

// ============================================================================
// Main Function
// ============================================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  try
  {
    auto node = std::make_shared<vineslam_ros::VineSLAMLidarOdometryICP>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("vineslam_lidar_odometry_icp"), "Fatal exception: %s", e.what());
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
