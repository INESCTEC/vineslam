#include <vineslam_ros/vineslam_localization.h>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include <chrono>
#include <sstream>
#include <iomanip>

namespace vineslam_ros
{

// ============================================================================
// CONSTRUCTOR & INITIALIZATION
// ============================================================================

VineSLAMLocalization::VineSLAMLocalization(const rclcpp::NodeOptions& node_options) : rclcpp::Node("vineslam_localization", node_options)
{
  RCLCPP_INFO(this->get_logger(), "Initializing VineSLAM Localization Component...");

  loadParameters();
  initializeTransforms();
  initializeCore();
  initializeRosInterface();

  RCLCPP_INFO(this->get_logger(), "VineSLAM Localization Component initialized successfully");
  RCLCPP_INFO(this->get_logger(), "Waiting for odometry to initialize particle filter...");
}

void VineSLAMLocalization::loadParameters()
{
  // Frame IDs
  this->declare_parameter("map_frame_id", config_.map_frame_id_);
  this->get_parameter("map_frame_id", config_.map_frame_id_);

  this->declare_parameter("base_frame_id", config_.base_frame_id_);
  this->get_parameter("base_frame_id", config_.base_frame_id_);

  this->declare_parameter("imu_frame_id", config_.imu_frame_id_);
  this->get_parameter("imu_frame_id", config_.imu_frame_id_);

  this->declare_parameter("gps_frame_id", config_.gps_frame_id_);
  this->get_parameter("gps_frame_id", config_.gps_frame_id_);

  // Particle filter configuration
  int num_particles_param;
  this->declare_parameter("num_particles", static_cast<int>(config_.num_particles_));
  this->get_parameter("num_particles", num_particles_param);
  config_.num_particles_ = static_cast<size_t>(num_particles_param);

  this->declare_parameter("min_translation_update", config_.min_translation_update_);
  this->get_parameter("min_translation_update", config_.min_translation_update_);

  this->declare_parameter("min_rotation_update", config_.min_rotation_update_);
  this->get_parameter("min_rotation_update", config_.min_rotation_update_);

  // Motion model noise parameters
  this->declare_parameter("motion_model.sigma_xx", pf_config_.motion_2d_config_.sigma_xx_);
  this->get_parameter("motion_model.sigma_xx", pf_config_.motion_2d_config_.sigma_xx_);

  this->declare_parameter("motion_model.sigma_yy", pf_config_.motion_2d_config_.sigma_yy_);
  this->get_parameter("motion_model.sigma_yy", pf_config_.motion_2d_config_.sigma_yy_);

  this->declare_parameter("motion_model.sigma_zz", pf_config_.motion_2d_config_.sigma_zz_);
  this->get_parameter("motion_model.sigma_zz", pf_config_.motion_2d_config_.sigma_zz_);

  this->declare_parameter("motion_model.sigma_xy", pf_config_.motion_2d_config_.sigma_xy_);
  this->get_parameter("motion_model.sigma_xy", pf_config_.motion_2d_config_.sigma_xy_);

  this->declare_parameter("motion_model.sigma_yaw_yaw", pf_config_.motion_2d_config_.sigma_yaw_yaw_);
  this->get_parameter("motion_model.sigma_yaw_yaw", pf_config_.motion_2d_config_.sigma_yaw_yaw_);

  this->declare_parameter("motion_model.sigma_yaw_trans", pf_config_.motion_2d_config_.sigma_yaw_trans_);
  this->get_parameter("motion_model.sigma_yaw_trans", pf_config_.motion_2d_config_.sigma_yaw_trans_);

  this->declare_parameter("motion_model.sigma_roll", pf_config_.motion_2d_config_.sigma_roll_);
  this->get_parameter("motion_model.sigma_roll", pf_config_.motion_2d_config_.sigma_roll_);

  this->declare_parameter("motion_model.sigma_pitch", pf_config_.motion_2d_config_.sigma_pitch_);
  this->get_parameter("motion_model.sigma_pitch", pf_config_.motion_2d_config_.sigma_pitch_);

  // GNSS configuration
  double datum_lat, datum_lon, datum_alt;
  this->declare_parameter("gnss.datum_latitude", 0.0);
  this->get_parameter("gnss.datum_latitude", datum_lat);

  this->declare_parameter("gnss.datum_longitude", 0.0);
  this->get_parameter("gnss.datum_longitude", datum_lon);

  this->declare_parameter("gnss.datum_altitude", 0.0);
  this->get_parameter("gnss.datum_altitude", datum_alt);

  this->declare_parameter("gnss.use_gnss", gnss_config_.use_gnss_);
  this->get_parameter("gnss.use_gnss", gnss_config_.use_gnss_);

  this->declare_parameter("gnss.use_heading", gnss_config_.use_heading_);
  this->get_parameter("gnss.use_heading", gnss_config_.use_heading_);

  this->declare_parameter("gnss.heading_offset", gnss_config_.heading_offset_);
  this->get_parameter("gnss.heading_offset", gnss_config_.heading_offset_);

  // Initialize geodetic converter
  geodetic_converter_ = std::make_unique<vineslam_core::Geodetic>(datum_lat, datum_lon, datum_alt);

  // IMU configuration
  this->declare_parameter("imu.use_imu", imu_config_.use_imu_);
  this->get_parameter("imu.use_imu", imu_config_.use_imu_);

  // Set up particle filter configuration
  pf_config_.num_particles_ = config_.num_particles_;
  pf_config_.motion_model_type_ = config_.motion_model_type_;
  pf_config_.resampling_type_ = config_.resampling_type_;
  pf_config_.min_translation_update_ = static_cast<float>(config_.min_translation_update_);
  pf_config_.min_rotation_update_ = static_cast<float>(config_.min_rotation_update_);
  pf_config_.force_update_interval_ = config_.force_update_interval_;

  RCLCPP_INFO(this->get_logger(), "Parameters loaded successfully");
}

void VineSLAMLocalization::initializeTransforms()
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  RCLCPP_INFO(this->get_logger(), "Transform system initialized");
}

void VineSLAMLocalization::initializeCore()
{
  try
  {
    gnss_model_ = std::make_shared<vineslam_core::GNSSMeasurementModel>(gnss_config_);
    imu_model_ = std::make_shared<vineslam_core::IMUMeasurementModel>(imu_config_);

    RCLCPP_INFO(this->get_logger(), "Core components initialized");
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize core components: %s", e.what());
    throw;
  }
}

void VineSLAMLocalization::initializeRosInterface()
{
  // Subscribers
  corners_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/corners", config_.queue_size_, std::bind(&VineSLAMLocalization::cornersCallback, this, std::placeholders::_1));
  planars_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/planars", config_.queue_size_, std::bind(&VineSLAMLocalization::planarsCallback, this, std::placeholders::_1));
  planars_less_flat_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/planars_less_flat", config_.queue_size_, std::bind(&VineSLAMLocalization::planarsLessFlatCallback, this, std::placeholders::_1));
  ground_plane_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/ground_plane", config_.queue_size_, std::bind(&VineSLAMLocalization::groundPlaneCallback, this, std::placeholders::_1));
  imu_subscriber_ = this->create_subscription<sensor_msgs::msg::Imu>("imu/data", config_.queue_size_, std::bind(&VineSLAMLocalization::imuCallback, this, std::placeholders::_1));
  gps_subscriber_ = this->create_subscription<sensor_msgs::msg::NavSatFix>("gps/fix", config_.queue_size_, std::bind(&VineSLAMLocalization::gpsCallback, this, std::placeholders::_1));
  gps_heading_subscriber_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>("gps/heading", config_.queue_size_, std::bind(&VineSLAMLocalization::gpsHeadingCallback, this, std::placeholders::_1));
  odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>("odom", config_.queue_size_, std::bind(&VineSLAMLocalization::odomCallback, this, std::placeholders::_1));

  // Publishers
  pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("vineslam/localization/pose", config_.queue_size_);
  particles_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("vineslam/localization/particles", config_.queue_size_);
  path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("vineslam/path", config_.queue_size_);
  gps_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("vineslam/input/gps", config_.queue_size_);
  odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("vineslam/input/odom", config_.queue_size_);
  stats_publisher_ = this->create_publisher<std_msgs::msg::String>("vineslam/localization/stats", config_.queue_size_);

  RCLCPP_INFO(this->get_logger(), "ROS interface initialized");
}

// ============================================================================
// SENSOR CALLBACKS
// ============================================================================

void VineSLAMLocalization::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!initialized_)
  {
    return;
  }

  // Extract roll and pitch from quaternion
  tf2::Quaternion quat;
  tf2::fromMsg(msg->orientation, quat);

  double roll, pitch, yaw;
  tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

  // Create and set IMU measurement
  vineslam_core::IMUMeasurement imu_measurement(static_cast<float>(roll), static_cast<float>(pitch), msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9);

  imu_model_->setMeasurement(imu_measurement);
  has_new_imu_data_ = true;
}

void VineSLAMLocalization::gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  if (!gnss_config_.use_gnss_ || init_odom_)
  {
    return;
  }

  if (!has_new_gnss_heading_data_ && gnss_config_.use_heading_)
  {
    RCLCPP_DEBUG(this->get_logger(), "Waiting for GNSS heading data");
    return;
  }

  try
  {
    // Convert geodetic coordinates to local NED frame
    double e, n, d;
    geodetic_converter_->geodetic2ned(msg->latitude, msg->longitude, msg->altitude, n, e, d);

    // Establish GNSS origin on first valid message
    if (!has_gnss_origin_)
    {
      init_gnss_pose_ = vineslam_core::Pose(static_cast<float>(e), static_cast<float>(n), static_cast<float>(-d), 0.0f, 0.0f, static_cast<float>(heading_data_));
      has_gnss_origin_ = true;

      initializeParticleFilterUsingGNSS();
      return;
    }

    if (!initialized_)
    {
      return;
    }

    // Create GNSS pose in ENU frame
    vineslam_core::Pose gps_position_enu(static_cast<float>(e), static_cast<float>(n), static_cast<float>(-d), 0.0f, 0.0f, static_cast<float>(heading_data_));

    // Extract accuracy from message
    float accuracy = 1.0f;
    if (msg->position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN || msg->position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED)
    {
      accuracy = std::sqrt(std::max({ msg->position_covariance[0], msg->position_covariance[4], msg->position_covariance[8] }));
    }

    // Create GNSS measurement
    vineslam_core::GNSSMeasurement gnss_measurement;
    gnss_measurement.position_ = gps_position_enu;
    gnss_measurement.heading_ = heading_data_;
    gnss_measurement.accuracy_ = accuracy;
    gnss_measurement.valid_ = true;
    gnss_measurement.has_heading_ = gnss_config_.use_heading_;
    gnss_measurement.position_covariance_.x_ = accuracy;
    gnss_measurement.position_covariance_.y_ = accuracy;
    gnss_measurement.position_covariance_.z_ = accuracy * 2.0f;

    gnss_model_->setMeasurement(gnss_measurement);
    has_new_gnss_data_ = true;

    // Publish GNSS pose for visualization
    geometry_msgs::msg::PoseStamped gnss_pose;
    gnss_pose.pose = poseToGeometryMsg(gps_position_enu);
    gnss_pose.header.stamp = this->now();
    gnss_pose.header.frame_id = config_.map_frame_id_;
    gps_publisher_->publish(gnss_pose);

    has_new_gnss_heading_data_ = false;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error processing GPS data: %s", e.what());
  }
}

void VineSLAMLocalization::gpsHeadingCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg)
{
  double offset = gnss_config_.heading_offset_ * M_PI / 180.0;

  if (initial_heading_offset_ == -1.0)
  {
    initial_heading_offset_ = msg->vector.z * M_PI / 180.0 + offset;
  }

  has_new_gnss_heading_data_ = true;
  heading_data_ = msg->vector.z * M_PI / 180.0 + offset;
}

void VineSLAMLocalization::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  auto start_time = std::chrono::high_resolution_clock::now();

  // Initialize odometry origin on first message
  if (init_odom_)
  {
    init_odom_pose_ = odomMsgToPose(msg);
    init_odom_ = false;

    RCLCPP_INFO(this->get_logger(), "Odometry origin set: x=%.2f, y=%.2f, yaw=%.2f", init_odom_pose_.x_, init_odom_pose_.y_, init_odom_pose_.Y_);

    // If not using GNSS, initialize at odometry origin
    if (!gnss_config_.use_gnss_)
    {
      initializeParticleFilterAtOrigin();
    }
    return;
  }

  if (!initialized_)
  {
    return;
  }

  // Transform odometry to map frame
  vineslam_core::Pose current_odom_raw = odomMsgToPose(msg);
  vineslam_core::Pose current_odom = transformOdomToMapFrame(current_odom_raw);

  // Perform localization update
  performLocalizationUpdate(current_odom, msg->header.stamp);

  // Update timing statistics
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  updateProcessingStats(duration.count() / 1000.0);

  // Publish odometry for visualization
  nav_msgs::msg::Odometry odom_msg = poseToOdometryMsg(current_odom);
  odom_msg.header.stamp = this->now();
  odom_msg.header.frame_id = config_.map_frame_id_;
  odom_msg.child_frame_id = config_.base_frame_id_;
  odom_publisher_->publish(odom_msg);
}

// ============================================================================
// FEATURE CALLBACKS
// ============================================================================

void VineSLAMLocalization::cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToCorners(msg, latest_corners_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert corners point cloud");
    return;
  }
  has_features_ = true;
}

void VineSLAMLocalization::planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToPlanars(msg, latest_planars_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars point cloud");
    return;
  }
  has_features_ = true;
}

void VineSLAMLocalization::planarsLessFlatCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToPlanars(msg, latest_planars_less_flat_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars_less_flat point cloud");
    return;
  }
  has_features_ = true;
}

void VineSLAMLocalization::groundPlaneCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToGroundPlane(msg, latest_ground_plane_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert ground plane point cloud");
    return;
  }
  has_features_ = true;
}

// ============================================================================
// PARTICLE FILTER INITIALIZATION
// ============================================================================

void VineSLAMLocalization::initializeParticleFilterAtOrigin()
{
  vineslam_core::Pose initial_pose(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

  particle_filter_ = std::make_unique<vineslam_core::ParticleFilter>(pf_config_);
  particle_filter_->initialize(initial_pose);

  last_odom_pose_ = initial_pose;
  initialized_ = true;

  RCLCPP_INFO(this->get_logger(), "Particle filter initialized at odometry origin [0, 0]");
}

void VineSLAMLocalization::initializeParticleFilterUsingGNSS()
{
  particle_filter_ = std::make_unique<vineslam_core::ParticleFilter>(pf_config_);
  particle_filter_->initialize(init_gnss_pose_);

  initialized_ = true;

  RCLCPP_INFO(this->get_logger(), "Particle filter initialized using GNSS [%.2f, %.2f, %.2f]", init_gnss_pose_.x_, init_gnss_pose_.y_, init_gnss_pose_.z_);
}

// ============================================================================
// LOCALIZATION UPDATE
// ============================================================================

void VineSLAMLocalization::performLocalizationUpdate(vineslam_core::Pose current_odom_transformed, const rclcpp::Time& timestamp)
{
  // Calculate odometry increment in map frame
  vineslam_core::Tf p_odom_tf = last_odom_pose_.toTf();
  vineslam_core::Tf c_odom_tf = current_odom_transformed.toTf();
  vineslam_core::Tf odom_inc_tf = p_odom_tf.inverse() * c_odom_tf;

  vineslam_core::Pose odom_increment(odom_inc_tf.R_array_, odom_inc_tf.t_array_);
  odom_increment.normalize();

  // Predict step
  particle_filter_->predict(odom_increment);

  // Clear and add measurement models
  particle_filter_->clearMeasurementModels();

  if (imu_model_->hasValidData() && has_new_imu_data_)
  {
    particle_filter_->addMeasurementModel(imu_model_);
    has_new_imu_data_ = false;
  }

  if (gnss_model_->hasValidData() && has_new_gnss_data_)
  {
    particle_filter_->addMeasurementModel(gnss_model_);
    has_new_gnss_data_ = false;
  }

  // Update step
  bool updated = particle_filter_->update();
  successful_updates_ += updated;

  // Publish results
  publishPose(timestamp);
  publishPath(timestamp);

  if (config_.publish_particles_)
  {
    publishParticles(timestamp);
  }

  if (config_.publish_stats_)
  {
    publishStats();
  }

  // Update state
  last_odom_pose_ = current_odom_transformed;
  last_update_time_ = timestamp;
  processed_updates_++;
}

// ============================================================================
// PUBLISHING
// ============================================================================

void VineSLAMLocalization::publishPose(const rclcpp::Time& timestamp)
{
  vineslam_core::Pose pose, uncertainty;
  particle_filter_->getEstimatedPoseWithUncertainty(pose, uncertainty);

  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = timestamp;
  pose_msg.header.frame_id = config_.map_frame_id_;
  pose_msg.pose.pose = poseToGeometryMsg(pose);

  auto covariance = covarianceFromPose(uncertainty);
  std::copy(covariance.begin(), covariance.end(), pose_msg.pose.covariance.begin());

  pose_publisher_->publish(pose_msg);

  if (config_.publish_tf_)
  {
    publishTransform(pose, timestamp);
  }
}

void VineSLAMLocalization::publishPath(const rclcpp::Time& timestamp)
{
  vineslam_core::Pose pose, uncertainty;
  particle_filter_->getEstimatedPoseWithUncertainty(pose, uncertainty);

  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = timestamp;
  pose_msg.header.frame_id = config_.map_frame_id_;
  pose_msg.pose = poseToGeometryMsg(pose);

  path_msg_.header.stamp = timestamp;
  path_msg_.header.frame_id = config_.map_frame_id_;
  path_msg_.poses.push_back(pose_msg);

  path_publisher_->publish(path_msg_);
}

void VineSLAMLocalization::publishParticles(const rclcpp::Time& timestamp)
{
  const auto& particles = particle_filter_->getParticlesRef();

  geometry_msgs::msg::PoseArray particles_msg;
  particles_msg.header.stamp = timestamp;
  particles_msg.header.frame_id = config_.map_frame_id_;
  particles_msg.poses.reserve(particles.size());

  for (const auto& particle : particles)
  {
    particles_msg.poses.push_back(poseToGeometryMsg(particle.pose_));
  }

  particles_publisher_->publish(particles_msg);
}

void VineSLAMLocalization::publishStats()
{
  std_msgs::msg::String stats_msg;
  stats_msg.data = generateStatsJson();
  stats_publisher_->publish(stats_msg);
}

void VineSLAMLocalization::publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = timestamp;
  transform_msg.header.frame_id = config_.base_frame_id_;
  transform_msg.child_frame_id = config_.map_frame_id_;

  // Create inverse transform (base_link -> map)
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

// ============================================================================
// CONVERSION UTILITIES
// ============================================================================

bool VineSLAMLocalization::pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners)
{
  try
  {
    corners.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    int corner_id = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++corner_id)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        vineslam_core::Point point(*iter_x, *iter_y, *iter_z);
        corners.emplace_back(point, 0, corner_id);
      }
    }

    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting corners: %s", e.what());
    return false;
  }
}

bool VineSLAMLocalization::pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars)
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

    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting planars: %s", e.what());
    return false;
  }
}

bool VineSLAMLocalization::pointCloudToGroundPlane(const sensor_msgs::msg::PointCloud2::SharedPtr msg, vineslam_core::SemiPlane& ground_plane)
{
  try
  {
    ground_plane.points_.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        ground_plane.points_.emplace_back(*iter_x, *iter_y, *iter_z);
      }
    }

    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting ground plane: %s", e.what());
    return false;
  }
}

vineslam_core::Pose VineSLAMLocalization::odomMsgToPose(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  float x = static_cast<float>(msg->pose.pose.position.x);
  float y = static_cast<float>(msg->pose.pose.position.y);
  float z = static_cast<float>(msg->pose.pose.position.z);

  tf2::Quaternion quat;
  tf2::fromMsg(msg->pose.pose.orientation, quat);

  double roll, pitch, yaw;
  tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

  return vineslam_core::Pose(x, y, z, static_cast<float>(roll), static_cast<float>(pitch), static_cast<float>(yaw));
}

geometry_msgs::msg::Pose VineSLAMLocalization::poseToGeometryMsg(const vineslam_core::Pose& pose)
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

nav_msgs::msg::Odometry VineSLAMLocalization::poseToOdometryMsg(const vineslam_core::Pose& pose)
{
  nav_msgs::msg::Odometry odom_msg;

  odom_msg.pose.pose.position.x = pose.x_;
  odom_msg.pose.pose.position.y = pose.y_;
  odom_msg.pose.pose.position.z = pose.z_;

  tf2::Quaternion quat;
  quat.setRPY(pose.R_, pose.P_, pose.Y_);
  odom_msg.pose.pose.orientation = tf2::toMsg(quat);

  return odom_msg;
}

std::array<double, 36> VineSLAMLocalization::covarianceFromPose(const vineslam_core::Pose& uncertainty)
{
  std::array<double, 36> covariance{};

  covariance[0] = uncertainty.x_ * uncertainty.x_;
  covariance[7] = uncertainty.y_ * uncertainty.y_;
  covariance[14] = uncertainty.z_ * uncertainty.z_;
  covariance[21] = uncertainty.R_ * uncertainty.R_;
  covariance[28] = uncertainty.P_ * uncertainty.P_;
  covariance[35] = uncertainty.Y_ * uncertainty.Y_;

  return covariance;
}

// ============================================================================
// COORDINATE TRANSFORMATIONS
// ============================================================================

vineslam_core::Pose VineSLAMLocalization::transformOdomToMapFrame(const vineslam_core::Pose& odom_pose)
{
  // Create transform from odometry origin to map frame
  tf2::Quaternion o2m_q;
  o2m_q.setRPY(init_odom_pose_.R_, init_odom_pose_.P_, init_odom_pose_.Y_);
  tf2::Transform odom2map(o2m_q, tf2::Vector3(init_odom_pose_.x_, init_odom_pose_.y_, init_odom_pose_.z_));

  // Create current odometry transform
  tf2::Quaternion odom_q;
  odom_q.setRPY(odom_pose.R_, odom_pose.P_, odom_pose.Y_);
  tf2::Transform odom_tf(odom_q, tf2::Vector3(odom_pose.x_, odom_pose.y_, odom_pose.z_));

  // Transform to map frame: T_map = T_odom2map^-1 * T_odom
  odom_tf = odom2map.inverseTimes(odom_tf);

  tf2::Vector3 trans = odom_tf.getOrigin();
  tf2::Quaternion rot = odom_tf.getRotation();

  vineslam_core::Pose relative_pose(trans.x(), trans.y(), 0.0f, 0.0f, 0.0f, static_cast<float>(tf2::getYaw(rot)));
  relative_pose.normalize();

  return relative_pose;
}

bool VineSLAMLocalization::getTransform(const std::string& source_frame, const std::string& target_frame, const rclcpp::Time& timestamp, geometry_msgs::msg::TransformStamped& transform)
{
  try
  {
    transform = tf_buffer_->lookupTransform(target_frame, source_frame, timestamp, rclcpp::Duration::from_seconds(config_.transform_timeout_));
    return true;
  }
  catch (const tf2::TransformException& e)
  {
    RCLCPP_WARN(this->get_logger(), "Could not get transform from %s to %s: %s", source_frame.c_str(), target_frame.c_str(), e.what());
    return false;
  }
}

// ============================================================================
// STATISTICS & MONITORING
// ============================================================================

void VineSLAMLocalization::updateProcessingStats(double processing_time)
{
  double alpha = (processed_updates_ > 100) ? 0.01 : (1.0 / processed_updates_);
  avg_processing_time_ = (1.0 - alpha) * avg_processing_time_ + alpha * processing_time;
}

std::string VineSLAMLocalization::generateStatsJson() const
{
  auto pf_stats = particle_filter_->getStats();

  std::ostringstream json;
  json << std::fixed << std::setprecision(3);
  json << "{";
  json << "\"processed_updates\":" << processed_updates_ << ",";
  json << "\"successful_updates\":" << successful_updates_ << ",";
  json << "\"success_rate\":" << (processed_updates_ > 0 ? (double)successful_updates_ / processed_updates_ : 0.0) << ",";
  json << "\"avg_processing_time_ms\":" << avg_processing_time_ << ",";
  json << "\"effective_sample_size\":" << pf_stats.effective_sample_size_ << ",";
  json << "\"last_resampled\":" << (pf_stats.last_resampled_ ? "true" : "false") << ",";
  json << "\"pose_uncertainty\":{";
  json << "\"x\":" << pf_stats.pose_uncertainty_.x_ << ",";
  json << "\"y\":" << pf_stats.pose_uncertainty_.y_ << ",";
  json << "\"yaw\":" << pf_stats.pose_uncertainty_.Y_;
  json << "},";
  json << "\"weight_stats\":{";
  json << "\"min\":" << pf_stats.min_weight_ << ",";
  json << "\"max\":" << pf_stats.max_weight_ << ",";
  json << "\"variance\":" << pf_stats.weight_variance_;
  json << "}";
  json << "}";

  return json.str();
}

bool VineSLAMLocalization::shouldPublishUpdate() const
{
  if (last_publish_time_.nanoseconds() == 0)
  {
    return true;
  }

  rclcpp::Time current_time = this->now();
  double elapsed_seconds = (current_time - last_publish_time_).seconds();
  return elapsed_seconds >= (1.0 / config_.max_publish_rate_);
}

}  // namespace vineslam_ros

// ============================================================================
// MAIN
// ============================================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  try
  {
    auto node = std::make_shared<vineslam_ros::VineSLAMLocalization>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("vineslam_localization"), "Exception: %s", e.what());
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
