/**
 * @file vineslam_lidar_odometry_icp.cpp
 * @brief ROS2 node implementation for LiDAR scan-to-scan odometry using ICP
 *
 * This node implements ICP-based odometry estimation, providing frame-to-frame
 * motion estimates from LiDAR features using the template-based ICP class.
 *
 * Added features:
 * - External odometry integration for initial guess
 * - IMU gyroscope integration for initial guess
 * - 2D mode (constrains to x, y, yaw only)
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
  this->declare_parameter("lidar_odom_frame_id", odom_frame_id_);
  this->get_parameter("lidar_odom_frame_id", odom_frame_id_);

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

  // External odometry integration
  this->declare_parameter("use_external_odom", config_.use_external_odom_);
  this->get_parameter("use_external_odom", config_.use_external_odom_);

  this->declare_parameter("use_imu", config_.use_imu_);
  this->get_parameter("use_imu", config_.use_imu_);

  this->declare_parameter("external_odom_timeout", config_.external_odom_timeout_);
  this->get_parameter("external_odom_timeout", config_.external_odom_timeout_);

  this->declare_parameter("imu_timeout", config_.imu_timeout_);
  this->get_parameter("imu_timeout", config_.imu_timeout_);

  // 2D mode
  this->declare_parameter("enable_2d_mode", config_.enable_2d_mode_);
  this->get_parameter("enable_2d_mode", config_.enable_2d_mode_);

  // Differential drive mode
  this->declare_parameter("enable_differential_drive", config_.enable_differential_drive_);
  this->get_parameter("enable_differential_drive", config_.enable_differential_drive_);

  RCLCPP_INFO(this->get_logger(), "Parameters loaded:");
  RCLCPP_INFO(this->get_logger(), "  ICP iterations: %d, tolerance: %.6f", config_.max_icp_iterations_, config_.icp_tolerance_);
  RCLCPP_INFO(this->get_logger(), "  Distance threshold: %.2f m", config_.icp_distance_threshold_);
  RCLCPP_INFO(this->get_logger(), "  Use corners: %s, Use planars: %s", config_.use_corners_ ? "yes" : "no", config_.use_planars_ ? "yes" : "no");
  RCLCPP_INFO(this->get_logger(), "  External odom: %s, IMU: %s", config_.use_external_odom_ ? "yes" : "no", config_.use_imu_ ? "yes" : "no");
  RCLCPP_INFO(this->get_logger(), "  2D mode: %s", config_.enable_2d_mode_ ? "yes" : "no");
  RCLCPP_INFO(this->get_logger(), "  Differential drive: %s", config_.enable_differential_drive_ ? "yes" : "no");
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

  // Initialize timers
  latest_imu_time_ = this->now();
  previous_imu_time_ = this->now();
  latest_external_odom_time_ = this->now();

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

  // External odometry subscriber (optional)
  if (config_.use_external_odom_)
  {
    external_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&VineSLAMLidarOdometryICP::externalOdomCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Subscribed to /odom for initial guess");
  }

  // IMU subscriber (optional)
  if (config_.use_imu_)
  {
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>("/imu/data", 10, std::bind(&VineSLAMLidarOdometryICP::imuCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Subscribed to /imu/data for gyroscope integration");
  }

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

void VineSLAMLidarOdometryICP::externalOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  latest_external_odom_ = msg;
  latest_external_odom_time_ = msg->header.stamp;
  has_external_odom_ = true;
}

void VineSLAMLidarOdometryICP::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  // Store IMU data in buffer (keep last 100 measurements)
  imu_buffer_.push_back(msg);
  if (imu_buffer_.size() > 100)
  {
    imu_buffer_.pop_front();
  }

  latest_imu_time_ = msg->header.stamp;
  has_imu_ = true;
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

vineslam_core::Tf VineSLAMLidarOdometryICP::computeInitialGuess()
{
  // Get current timestamp
  rclcpp::Time current_time = (latest_corners_time_ > latest_planars_time_) ? latest_corners_time_ : latest_planars_time_;

  // Priority 1: External odometry + IMU
  if (config_.use_external_odom_ && config_.use_imu_ && has_external_odom_ && has_imu_)
  {
    double odom_age = (current_time - latest_external_odom_time_).seconds();
    if (odom_age < config_.external_odom_timeout_)
    {
      // Extract translation from external odometry
      float dx = latest_external_odom_->twist.twist.linear.x * odom_age;
      float dy = latest_external_odom_->twist.twist.linear.y * odom_age;
      float dz = config_.enable_2d_mode_ ? 0.0f : latest_external_odom_->twist.twist.linear.z * odom_age;

      // Integrate gyroscope for rotation
      double dt = (current_time - previous_imu_time_).seconds();
      float dyaw = integrateGyroscope(dt);

      // Create transformation
      std::array<float, 9> R;
      if (config_.enable_2d_mode_)
      {
        float c = std::cos(dyaw);
        float s = std::sin(dyaw);
        R = { c, -s, 0, s, c, 0, 0, 0, 1 };
      }
      else
      {
        // For 3D, apply yaw rotation
        float c = std::cos(dyaw);
        float s = std::sin(dyaw);
        R = { c, -s, 0, s, c, 0, 0, 0, 1 };
      }

      std::array<float, 3> t = { dx, dy, dz };

      RCLCPP_DEBUG(this->get_logger(), "Initial guess: odom+imu (dx=%.3f, dy=%.3f, dyaw=%.3f°)", dx, dy, dyaw * 180.0 / M_PI);
      return vineslam_core::Tf(R, t);
    }
  }

  // Priority 2: External odometry only
  if (config_.use_external_odom_ && has_external_odom_)
  {
    double odom_age = (current_time - latest_external_odom_time_).seconds();
    if (odom_age < config_.external_odom_timeout_)
    {
      // Estimate motion from velocity
      float dx = latest_external_odom_->twist.twist.linear.x * odom_age;
      float dy = latest_external_odom_->twist.twist.linear.y * odom_age;
      float dz = config_.enable_2d_mode_ ? 0.0f : latest_external_odom_->twist.twist.linear.z * odom_age;
      float dyaw = latest_external_odom_->twist.twist.angular.z * odom_age;

      if (config_.enable_2d_mode_)
      {
        dz = 0.0f;
      }

      float c = std::cos(dyaw);
      float s = std::sin(dyaw);
      std::array<float, 9> R = { c, -s, 0, s, c, 0, 0, 0, 1 };
      std::array<float, 3> t = { dx, dy, dz };

      RCLCPP_DEBUG(this->get_logger(), "Initial guess: odom (dx=%.3f, dy=%.3f, dyaw=%.3f°)", dx, dy, dyaw * 180.0 / M_PI);
      return vineslam_core::Tf(R, t);
    }
  }

  // Priority 3: IMU gyroscope only
  if (config_.use_imu_ && has_imu_)
  {
    double imu_age = (current_time - latest_imu_time_).seconds();
    if (imu_age < config_.imu_timeout_)
    {
      double dt = (current_time - previous_imu_time_).seconds();
      float dyaw = integrateGyroscope(dt);

      float c = std::cos(dyaw);
      float s = std::sin(dyaw);
      std::array<float, 9> R = { c, -s, 0, s, c, 0, 0, 0, 1 };
      std::array<float, 3> t = { 0, 0, 0 };

      RCLCPP_DEBUG(this->get_logger(), "Initial guess: imu (dyaw=%.3f°)", dyaw * 180.0 / M_PI);
      return vineslam_core::Tf(R, t);
    }
  }

  // Priority 4: Constant velocity model
  if (config_.use_constant_velocity_ && total_frames_ > 2)
  {
    std::array<float, 9> R_vel;
    velocity_.toRotMatrix(R_vel);
    std::array<float, 3> t_vel = { velocity_.x_, velocity_.y_, velocity_.z_ };

    RCLCPP_DEBUG(this->get_logger(), "Initial guess: velocity model");
    return vineslam_core::Tf(R_vel, t_vel);
  }

  // Default: Identity transformation
  std::array<float, 9> R_id = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
  std::array<float, 3> t_id = { 0, 0, 0 };

  RCLCPP_DEBUG(this->get_logger(), "Initial guess: identity");
  return vineslam_core::Tf(R_id, t_id);
}

float VineSLAMLidarOdometryICP::integrateGyroscope(double dt)
{
  if (imu_buffer_.empty() || dt <= 0.0)
  {
    return 0.0f;
  }

  // Integrate angular velocity over time window
  float dyaw = 0.0f;
  rclcpp::Time target_time = latest_imu_time_;
  rclcpp::Time start_time = rclcpp::Time(target_time.nanoseconds() - static_cast<int64_t>(dt * 1e9));

  for (const auto& imu_msg : imu_buffer_)
  {
    rclcpp::Time msg_time = imu_msg->header.stamp;
    if (msg_time >= start_time && msg_time <= target_time)
    {
      dyaw += imu_msg->angular_velocity.z * dt / imu_buffer_.size();
    }
  }

  // Update time tracking
  previous_imu_time_ = latest_imu_time_;

  return dyaw;
}

void VineSLAMLidarOdometryICP::apply2DConstraint(vineslam_core::Pose& pose)
{
  if (config_.enable_2d_mode_)
  {
    pose.z_ = 0.0f;
    pose.R_ = 0.0f;
    pose.P_ = 0.0f;
  }
}

void VineSLAMLidarOdometryICP::applyDifferentialDriveConstraint(vineslam_core::Pose& pose, const vineslam_core::Pose& reference_pose)
{
  if (config_.enable_differential_drive_)
  {
    // Differential drive robots can only:
    // 1. Move forward/backward along their current heading
    // 2. Rotate in place
    // This means NO lateral (y) motion in the robot's local frame

    // Get the current yaw angle from reference pose
    float current_yaw = reference_pose.Y_;

    // Transform the incremental motion to local robot frame
    float dx_global = pose.x_;
    float dy_global = pose.y_;

    float cos_yaw = std::cos(current_yaw);
    float sin_yaw = std::sin(current_yaw);

    // Rotate to robot local frame
    float dx_local = cos_yaw * dx_global + sin_yaw * dy_global;
    float dy_local = -sin_yaw * dx_global + cos_yaw * dy_global;

    // Zero out lateral motion (this is the key constraint!)
    dy_local = 0.0f;

    // Rotate back to global frame
    pose.x_ = cos_yaw * dx_local - sin_yaw * dy_local;
    pose.y_ = sin_yaw * dx_local + cos_yaw * dy_local;

    // Also apply 2D constraint (differential drives are ground robots)
    pose.z_ = 0.0f;
    pose.R_ = 0.0f;
    pose.P_ = 0.0f;

    RCLCPP_DEBUG(this->get_logger(), "Differential constraint: dx_local=%.3f, dy_local_before=%.3f (zeroed), dyaw=%.2f°", dx_local, dy_global, pose.Y_ * 180.0 / M_PI);
  }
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

  // Compute initial guess from available sources
  vineslam_core::Tf initial_guess = computeInitialGuess();

  // Run ICP alignment
  vineslam_core::Tf combined_transform = initial_guess;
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

  // Align planars (commented out in original code)
  // if (config_.use_planars_ && !current_planars_.empty() && !previous_planars_.empty())
  // {
  //   icp_planars_->setInputTarget(planar_map_.get());
  //   icp_planars_->setInputSource(current_planars_);
  //
  //   float planar_rms;
  //   std::vector<vineslam_core::Planar> aligned_planars;
  //
  //   if (icp_planars_->align(initial_guess, planar_rms, aligned_planars))
  //   {
  //     vineslam_core::Tf planar_tf;
  //     icp_planars_->getTransform(planar_tf);
  //     combined_transform = planar_tf;
  //     total_rms += planar_rms;
  //     num_alignments++;
  //     success = true;
  //
  //     RCLCPP_DEBUG(this->get_logger(), "Planar ICP: RMS=%.4f", planar_rms);
  //   }
  //   else
  //   {
  //     RCLCPP_WARN(this->get_logger(), "Planar ICP failed");
  //   }
  // }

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

    // Apply differential drive constraint BEFORE accumulation (on incremental pose)
    if (config_.enable_differential_drive_)
    {
      applyDifferentialDriveConstraint(incremental_pose, accumulated_pose_);

      // Recreate transformation matrix after constraint
      std::array<float, 9> R_constrained;
      incremental_pose.toRotMatrix(R_constrained);
      std::array<float, 3> t_constrained = { incremental_pose.x_, incremental_pose.y_, incremental_pose.z_ };
      combined_transform = vineslam_core::Tf(R_constrained, t_constrained);
    }
    // Otherwise apply 2D constraint if enabled (and differential not enabled)
    else if (config_.enable_2d_mode_)
    {
      apply2DConstraint(incremental_pose);

      // Recreate transformation matrix after constraint
      std::array<float, 9> R_constrained;
      incremental_pose.toRotMatrix(R_constrained);
      std::array<float, 3> t_constrained = { incremental_pose.x_, incremental_pose.y_, incremental_pose.z_ };
      combined_transform = vineslam_core::Tf(R_constrained, t_constrained);
    }

    // Update accumulated pose (compose transformations)
    std::array<float, 9> R_acc;
    accumulated_pose_.toRotMatrix(R_acc);
    std::array<float, 3> t_acc = { accumulated_pose_.x_, accumulated_pose_.y_, accumulated_pose_.z_ };
    vineslam_core::Tf tf_acc(R_acc, t_acc);

    vineslam_core::Tf new_accumulated = tf_acc * combined_transform;
    accumulated_pose_ = vineslam_core::Pose(new_accumulated.R_array_, new_accumulated.t_array_);

    // Apply constraints to accumulated pose for consistency
    if (config_.enable_differential_drive_)
    {
      // Differential drive already constrains to 2D, just ensure consistency
      accumulated_pose_.z_ = 0.0f;
      accumulated_pose_.R_ = 0.0f;
      accumulated_pose_.P_ = 0.0f;
    }
    else if (config_.enable_2d_mode_)
    {
      apply2DConstraint(accumulated_pose_);
    }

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
