/**
 * @file vineslam_lidar_odometry.cpp
 * @brief ROS2 node implementation for LiDAR scan-to-scan odometry
 *
 * This node implements the LeGO-LOAM feature association and odometry
 * estimation, providing frame-to-frame motion estimates from extracted
 * LiDAR features.
 *
 * @author VineSLAM Development Team
 * @date 2025
 */

#include <vineslam_ros/vineslam_lidar_odometry.h>

#include <chrono>
#include <sstream>
#include <iomanip>

namespace vineslam_ros
{

// ============================================================================
// Constructor & Initialization
// ============================================================================

VineSLAMLidarOdometry::VineSLAMLidarOdometry(const rclcpp::NodeOptions& node_options) : rclcpp::Node("vineslam_lidar_odometry", node_options)
{
  RCLCPP_INFO(this->get_logger(), "============================================");
  RCLCPP_INFO(this->get_logger(), "  VineSLAM LiDAR Odometry Component");
  RCLCPP_INFO(this->get_logger(), "  Algorithm: LeGO-LOAM Feature Association");
  RCLCPP_INFO(this->get_logger(), "============================================");

  loadParameters();
  initializeCore();
  initializeRosInterface();

  RCLCPP_INFO(this->get_logger(), "Initialization complete");
  RCLCPP_INFO(this->get_logger(), "Waiting for corner and planar features...");
}

void VineSLAMLidarOdometry::loadParameters()
{
  RCLCPP_INFO(this->get_logger(), "Loading parameters...");

  // Frame IDs
  this->declare_parameter("odom_frame_id", config_.odom_frame_id_);
  this->get_parameter("odom_frame_id", config_.odom_frame_id_);

  this->declare_parameter("base_frame_id", config_.base_frame_id_);
  this->get_parameter("base_frame_id", config_.base_frame_id_);

  this->declare_parameter("lidar_frame_id", config_.lidar_frame_id_);
  this->get_parameter("lidar_frame_id", config_.lidar_frame_id_);

  // Publishing options
  this->declare_parameter("publish_tf", config_.publish_tf_);
  this->get_parameter("publish_tf", config_.publish_tf_);

  this->declare_parameter("publish_path", config_.publish_path_);
  this->get_parameter("publish_path", config_.publish_path_);

  this->declare_parameter("publish_stats", config_.publish_stats_);
  this->get_parameter("publish_stats", config_.publish_stats_);

  this->declare_parameter("max_publish_rate", config_.max_publish_rate_);
  this->get_parameter("max_publish_rate", config_.max_publish_rate_);

  // Core odometry parameters
  this->declare_parameter("use_constant_velocity_model", core_config_.use_constant_velocity_model_);
  this->get_parameter("use_constant_velocity_model", core_config_.use_constant_velocity_model_);

  this->declare_parameter("min_corner_correspondences", static_cast<int>(core_config_.min_corner_correspondences_));
  int min_corner;
  this->get_parameter("min_corner_correspondences", min_corner);
  core_config_.min_corner_correspondences_ = static_cast<size_t>(min_corner);

  this->declare_parameter("min_planar_correspondences", static_cast<int>(core_config_.min_planar_correspondences_));
  int min_planar;
  this->get_parameter("min_planar_correspondences", min_planar);
  core_config_.min_planar_correspondences_ = static_cast<size_t>(min_planar);

  // Feature matcher parameters
  this->declare_parameter("max_correspondence_distance", core_config_.matcher_config_.max_correspondence_distance_);
  this->get_parameter("max_correspondence_distance", core_config_.matcher_config_.max_correspondence_distance_);

  this->declare_parameter("corner_distance_threshold", core_config_.matcher_config_.corner_distance_threshold_);
  this->get_parameter("corner_distance_threshold", core_config_.matcher_config_.corner_distance_threshold_);

  this->declare_parameter("planar_distance_threshold", core_config_.matcher_config_.planar_distance_threshold_);
  this->get_parameter("planar_distance_threshold", core_config_.matcher_config_.planar_distance_threshold_);

  this->declare_parameter("scan_line_threshold", static_cast<int>(core_config_.matcher_config_.scan_line_threshold_));
  int scan_line_thresh;
  this->get_parameter("scan_line_threshold", scan_line_thresh);
  core_config_.matcher_config_.scan_line_threshold_ = static_cast<size_t>(scan_line_thresh);

  // Optimization parameters
  this->declare_parameter("max_surf_iterations", core_config_.max_surf_iterations_);
  this->get_parameter("max_surf_iterations", core_config_.max_surf_iterations_);

  this->declare_parameter("max_corner_iterations", core_config_.max_corner_iterations_);
  this->get_parameter("max_corner_iterations", core_config_.max_corner_iterations_);

  this->declare_parameter("rotation_convergence_threshold", core_config_.rotation_convergence_threshold_);
  this->get_parameter("rotation_convergence_threshold", core_config_.rotation_convergence_threshold_);

  this->declare_parameter("translation_convergence_threshold", core_config_.translation_convergence_threshold_);
  this->get_parameter("translation_convergence_threshold", core_config_.translation_convergence_threshold_);

  RCLCPP_INFO(this->get_logger(), "Parameters loaded:");
  RCLCPP_INFO(this->get_logger(), "  Frame IDs: %s -> %s", config_.base_frame_id_.c_str(), config_.odom_frame_id_.c_str());
  RCLCPP_INFO(this->get_logger(), "  Min correspondences: %zu corners, %zu planars", core_config_.min_corner_correspondences_, core_config_.min_planar_correspondences_);
  RCLCPP_INFO(this->get_logger(), "  Constant velocity model: %s", core_config_.use_constant_velocity_model_ ? "enabled" : "disabled");
}

void VineSLAMLidarOdometry::initializeCore()
{
  try
  {
    lidar_odometry_ = std::make_unique<vineslam_core::LidarOdometry>(core_config_);
    RCLCPP_INFO(this->get_logger(), "Core LiDAR odometry initialized");
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize core: %s", e.what());
    throw;
  }
}

void VineSLAMLidarOdometry::initializeRosInterface()
{
  // Create subscribers
  corners_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/corners", config_.queue_size_, std::bind(&VineSLAMLidarOdometry::cornersCallback, this, std::placeholders::_1));

  planars_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/planars", config_.queue_size_, std::bind(&VineSLAMLidarOdometry::planarsCallback, this, std::placeholders::_1));

  // Create publishers
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("vineslam/lidar_odom", config_.queue_size_);

  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("vineslam/lidar_odom/pose", config_.queue_size_);

  stats_pub_ = this->create_publisher<std_msgs::msg::String>("vineslam/lidar_odom/stats", config_.queue_size_);

  // Create TF broadcaster
  if (config_.publish_tf_)
  {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  RCLCPP_INFO(this->get_logger(), "ROS2 interface initialized");
  RCLCPP_INFO(this->get_logger(), "  Subscribed to: vineslam/features/corners");
  RCLCPP_INFO(this->get_logger(), "  Subscribed to: vineslam/features/planars");
  RCLCPP_INFO(this->get_logger(), "  Publishing to: vineslam/lidar_odom");
  RCLCPP_INFO(this->get_logger(), "  TF publishing: %s", config_.publish_tf_ ? "enabled" : "disabled");
}

// ============================================================================
// Callback Methods
// ============================================================================

void VineSLAMLidarOdometry::cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToCorners(msg, latest_corners_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert corners point cloud");
    return;
  }

  latest_corners_time_ = msg->header.stamp;
  has_corners_ = true;

  // Try to process if both features available and synchronized
  if (has_corners_ && has_planars_)
  {
    double time_diff = std::abs((latest_corners_time_ - latest_planars_time_).seconds());
    if (time_diff < config_.max_feature_time_diff_)
    {
      processOdometry();
    }
    else
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Feature timestamps not synchronized: %.3fs difference", time_diff);
    }
  }
}

void VineSLAMLidarOdometry::planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToPlanars(msg, latest_planars_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars point cloud");
    return;
  }

  latest_planars_time_ = msg->header.stamp;
  has_planars_ = true;

  // Try to process if both features available and synchronized
  if (has_corners_ && has_planars_)
  {
    double time_diff = std::abs((latest_corners_time_ - latest_planars_time_).seconds());
    if (time_diff < config_.max_feature_time_diff_)
    {
      processOdometry();
    }
    else
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Feature timestamps not synchronized: %.3fs difference", time_diff);
    }
  }
}

// ============================================================================
// Processing Methods
// ============================================================================

void VineSLAMLidarOdometry::processOdometry()
{
  auto start_time = std::chrono::high_resolution_clock::now();

  // Compute odometry
  vineslam_core::LidarOdometryResult result;
  bool success = lidar_odometry_->computeOdometry(latest_corners_, latest_planars_, result);

  // Update timing
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  double processing_time = duration.count() / 1000.0;
  updateProcessingStats(processing_time);

  if (!success)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Odometry computation failed: insufficient correspondences");

    // Reset flags
    has_corners_ = false;
    has_planars_ = false;
    return;
  }

  // Use the most recent timestamp
  rclcpp::Time timestamp = (latest_corners_time_ > latest_planars_time_) ? latest_corners_time_ : latest_planars_time_;

  // Publish results
  if (shouldPublish())
  {
    publishOdometry(result, timestamp);
    publishPose(result, timestamp);

    if (config_.publish_tf_)
    {
      publishTransform(result.accumulated_pose_, timestamp);
    }

    last_publish_time_ = this->now();
  }

  // Publish stats periodically
  if (config_.publish_stats_ && processed_frames_ % 10 == 0)
  {
    publishStats();
  }

  // Log info periodically
  if (processed_frames_ % 50 == 0)
  {
    logProcessingInfo(result);
  }

  // Reset feature flags
  has_corners_ = false;
  has_planars_ = false;
}

// ============================================================================
// Publishing Methods
// ============================================================================

void VineSLAMLidarOdometry::publishOdometry(const vineslam_core::LidarOdometryResult& result, const rclcpp::Time& timestamp)
{
  nav_msgs::msg::Odometry odom_msg;

  odom_msg.header.stamp = timestamp;
  odom_msg.header.frame_id = config_.odom_frame_id_;
  odom_msg.child_frame_id = config_.base_frame_id_;

  // Set pose
  odom_msg.pose.pose = poseToGeometryMsg(result.accumulated_pose_);

  // Set covariance (simplified - based on correspondences and degeneracy)
  float pos_var = 0.01f;   // 10cm standard deviation
  float rot_var = 0.001f;  // ~1.8 degrees standard deviation

  if (result.is_degenerate_)
  {
    pos_var *= 10.0f;  // Increase uncertainty for degenerate cases
    rot_var *= 10.0f;
  }

  // Scale by correspondence quality
  float correspondence_quality = static_cast<float>(result.corner_correspondences_ + result.planar_correspondences_) / (core_config_.min_corner_correspondences_ + core_config_.min_planar_correspondences_);
  correspondence_quality = std::max(0.1f, std::min(1.0f, correspondence_quality));
  pos_var /= correspondence_quality;
  rot_var /= correspondence_quality;

  odom_msg.pose.covariance[0] = pos_var;   // x
  odom_msg.pose.covariance[7] = pos_var;   // y
  odom_msg.pose.covariance[14] = pos_var;  // z
  odom_msg.pose.covariance[21] = rot_var;  // roll
  odom_msg.pose.covariance[28] = rot_var;  // pitch
  odom_msg.pose.covariance[35] = rot_var;  // yaw

  odom_pub_->publish(odom_msg);
}

void VineSLAMLidarOdometry::publishPose(const vineslam_core::LidarOdometryResult& result, const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::PoseStamped pose_msg;

  pose_msg.header.stamp = timestamp;
  pose_msg.header.frame_id = config_.odom_frame_id_;
  pose_msg.pose = poseToGeometryMsg(result.accumulated_pose_);

  pose_pub_->publish(pose_msg);
}

void VineSLAMLidarOdometry::publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;

  transform_msg.header.stamp = timestamp;
  transform_msg.header.frame_id = config_.base_frame_id_;
  transform_msg.child_frame_id = config_.odom_frame_id_;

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

void VineSLAMLidarOdometry::publishStats()
{
  std_msgs::msg::String stats_msg;
  stats_msg.data = generateStatsJson();
  stats_pub_->publish(stats_msg);
}

// ============================================================================
// Utility Methods
// ============================================================================

bool VineSLAMLidarOdometry::shouldPublish() const
{
  if (last_publish_time_.nanoseconds() == 0)
  {
    return true;  // First publication
  }

  rclcpp::Time current_time = this->now();
  double elapsed_seconds = (current_time - last_publish_time_).seconds();
  return elapsed_seconds >= (1.0 / config_.max_publish_rate_);
}

bool VineSLAMLidarOdometry::pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners)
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

bool VineSLAMLidarOdometry::pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars)
{
  try
  {
    planars.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_intensity(*msg, "intensity");

    int planar_id = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++iter_intensity, ++planar_id)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        vineslam_core::Point point(*iter_x, *iter_y, *iter_z, *iter_intensity);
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

geometry_msgs::msg::Pose VineSLAMLidarOdometry::poseToGeometryMsg(const vineslam_core::Pose& pose)
{
  geometry_msgs::msg::Pose pose_msg;

  // Set position
  pose_msg.position.x = pose.x_;
  pose_msg.position.y = pose.y_;
  pose_msg.position.z = pose.z_;

  // Convert RPY to quaternion
  tf2::Quaternion quat;
  quat.setRPY(pose.R_, pose.P_, pose.Y_);
  pose_msg.orientation = tf2::toMsg(quat);

  return pose_msg;
}

std::string VineSLAMLidarOdometry::generateStatsJson() const
{
  auto stats = lidar_odometry_->getStats();

  std::ostringstream json;
  json << std::fixed << std::setprecision(3);
  json << "{";
  json << "\"total_frames\":" << stats.total_frames_processed_ << ",";
  json << "\"successful_frames\":" << stats.successful_frames_ << ",";
  json << "\"failed_frames\":" << stats.failed_frames_ << ",";
  json << "\"success_rate\":" << (stats.total_frames_processed_ > 0 ? (double)stats.successful_frames_ / stats.total_frames_processed_ : 0.0) << ",";
  json << "\"avg_corner_correspondences\":" << stats.avg_corner_correspondences_ << ",";
  json << "\"avg_planar_correspondences\":" << stats.avg_planar_correspondences_ << ",";
  json << "\"avg_optimization_time_ms\":" << stats.avg_optimization_time_ms_ << ",";
  json << "\"avg_total_time_ms\":" << stats.avg_total_time_ms_ << ",";
  json << "\"degenerate_frames\":" << stats.degenerate_frames_ << ",";
  json << "\"ros_processing_time_ms\":" << avg_processing_time_ms_;
  json << "}";

  return json.str();
}

void VineSLAMLidarOdometry::updateProcessingStats(double processing_time)
{
  processed_frames_++;

  double alpha = (processed_frames_ > 100) ? 0.01 : (1.0 / processed_frames_);
  avg_processing_time_ms_ = (1.0 - alpha) * avg_processing_time_ms_ + alpha * processing_time;
}

void VineSLAMLidarOdometry::logProcessingInfo(const vineslam_core::LidarOdometryResult& result)
{
  auto stats = lidar_odometry_->getStats();

  RCLCPP_INFO(this->get_logger(), "========================================");
  RCLCPP_INFO(this->get_logger(), "Frames: %zu | Success: %.1f%%", stats.total_frames_processed_, (stats.total_frames_processed_ > 0 ? 100.0 * stats.successful_frames_ / stats.total_frames_processed_ : 0.0));
  RCLCPP_INFO(this->get_logger(), "Correspondences: %.0f corners, %.0f planars", stats.avg_corner_correspondences_, stats.avg_planar_correspondences_);
  RCLCPP_INFO(this->get_logger(), "Latest increment: dx=%.3f, dy=%.3f, dyaw=%.3f°%s", result.incremental_pose_.x_, result.incremental_pose_.y_, result.incremental_pose_.Y_ * 180.0 / M_PI, result.is_degenerate_ ? " [DEGENERATE]" : "");
  RCLCPP_INFO(this->get_logger(), "Timing: opt=%.1fms, total=%.1fms", stats.avg_optimization_time_ms_, avg_processing_time_ms_);
  RCLCPP_INFO(this->get_logger(), "========================================");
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
    auto node = std::make_shared<vineslam_ros::VineSLAMLidarOdometry>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("vineslam_lidar_odometry"), "Fatal exception: %s", e.what());
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
