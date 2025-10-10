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
  this->declare_parameter("world_frame_id", core_params_.world_frame_id_);
  this->get_parameter("world_frame_id", core_params_.world_frame_id_);

  this->declare_parameter("base_frame_id", core_params_.base_frame_id_);
  this->get_parameter("base_frame_id", core_params_.base_frame_id_);

  this->declare_parameter("imu_frame_id", core_params_.imu_frame_id_);
  this->get_parameter("imu_frame_id", core_params_.imu_frame_id_);

  this->declare_parameter("gps_frame_id", core_params_.gps_frame_id_);
  this->get_parameter("gps_frame_id", core_params_.gps_frame_id_);

  // Particle filter configuration
  this->declare_parameter("num_particles", static_cast<int>(pf_config_.num_particles_));
  this->get_parameter("num_particles", pf_config_.num_particles_);

  this->declare_parameter("min_translation_update", pf_config_.min_translation_update_);
  this->get_parameter("min_translation_update", pf_config_.min_translation_update_);

  this->declare_parameter("min_rotation_update", pf_config_.min_rotation_update_);
  this->get_parameter("min_rotation_update", pf_config_.min_rotation_update_);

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
  this->declare_parameter("gnss.datum_latitude", gnss_config_.datum_latitude_);
  this->get_parameter("gnss.datum_latitude", gnss_config_.datum_latitude_);

  this->declare_parameter("gnss.datum_longitude", gnss_config_.datum_longitude_);
  this->get_parameter("gnss.datum_longitude", gnss_config_.datum_longitude_);

  this->declare_parameter("gnss.datum_altitude", gnss_config_.datum_altitude_);
  this->get_parameter("gnss.datum_altitude", gnss_config_.datum_altitude_);

  this->declare_parameter("gnss.use_gnss", gnss_config_.use_gnss_);
  this->get_parameter("gnss.use_gnss", gnss_config_.use_gnss_);

  this->declare_parameter("gnss.use_heading", gnss_config_.use_heading_);
  this->get_parameter("gnss.use_heading", gnss_config_.use_heading_);

  this->declare_parameter("gnss.heading_offset", gnss_config_.heading_offset_);
  this->get_parameter("gnss.heading_offset", gnss_config_.heading_offset_);

  // Initialize geodetic converter
  geodetic_converter_ = std::make_unique<vineslam_core::Geodetic>(gnss_config_.datum_latitude_, gnss_config_.datum_longitude_, gnss_config_.datum_altitude_);

  // IMU configuration
  this->declare_parameter("imu.use_imu", imu_config_.use_imu_);
  this->get_parameter("imu.use_imu", imu_config_.use_imu_);

  // ========================================================================
  // LiDAR Measurement Model Configuration
  // ========================================================================
  this->declare_parameter("lidar.use_lidar", lidar_config_.use_lidar_);  // Reuse as enable flag
  this->get_parameter("lidar.use_lidar", lidar_config_.use_lidar_);

  this->declare_parameter("lidar.use_gpu", lidar_config_.use_gpu_);
  this->get_parameter("lidar.use_gpu", lidar_config_.use_gpu_);

  // ========================================================================
  // TopologicalMap Parameters
  // ========================================================================
  this->declare_parameter("topological_map.folder", std::string(""));
  this->get_parameter("topological_map.folder", core_params_.topological_map_folder_);

  this->declare_parameter("topological_map.dimensions.x", 50.0);
  this->get_parameter("topological_map.dimensions.x", core_params_.topological_map_dim_x_);

  this->declare_parameter("topological_map.dimensions.y", 50.0);
  this->get_parameter("topological_map.dimensions.y", core_params_.topological_map_dim_y_);

  this->declare_parameter("topological_map.dimensions.square_size", 5.0);
  this->get_parameter("topological_map.dimensions.square_size", core_params_.topological_map_dim_square_size_);

  this->declare_parameter("grid_map.origin.z", 0.0);
  this->get_parameter("grid_map.origin.z", core_params_.gridmap_origin_z_);

  this->declare_parameter("grid_map.height", 10.0);
  this->get_parameter("grid_map.height", core_params_.gridmap_height_);

  this->declare_parameter("grid_map.resolution", 10.0);
  this->get_parameter("grid_map.resolution", core_params_.gridmap_resolution_);

  core_params_.topological_map_input_file_ = core_params_.topological_map_folder_ + "map.xml";
  core_params_.map_output_folder_ = core_params_.topological_map_folder_ + "output_map/";
  core_params_.grid_map_files_folder_ = core_params_.topological_map_folder_ + "nodes/";

  // ========================================================================
  // Feature Mapper Configuration (for online mapping)
  // ========================================================================
  this->declare_parameter("mapping.enable_mapping", false);
  this->get_parameter("mapping.enable_mapping", config_.enable_mapping_);

  RCLCPP_INFO(this->get_logger(), "Parameters loaded successfully");
  RCLCPP_INFO(this->get_logger(), "LiDAR localization: %s", lidar_config_.use_lidar_ ? "ENABLED" : "DISABLED");
  RCLCPP_INFO(this->get_logger(), "Feature mapping: %s", config_.enable_mapping_ ? "ENABLED" : "DISABLED");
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
    // Initialize measurement models
    gnss_model_ = std::make_shared<vineslam_core::GNSSMeasurementModel>(gnss_config_);
    imu_model_ = std::make_shared<vineslam_core::IMUMeasurementModel>(imu_config_);

    // Load localization map if enabled
    if (lidar_config_.use_lidar_)
    {
      loadTopologicalMap();
    }

    // Initialize feature mapper if enabled
    if (config_.enable_mapping_)
    {
      initializeFeatureMapper();
    }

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
  corners_map_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/mapping/corners", config_.queue_size_);
  planars_map_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/mapping/planars", config_.queue_size_);
  topological_map_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("vineslam/mapping/topological", config_.queue_size_);

  // Mapping statistics publisher
  if (config_.enable_mapping_)
  {
    // Timer for periodic mapping stats
    mapping_stats_publisher_ = this->create_publisher<std_msgs::msg::String>("vineslam/mapping/stats", config_.queue_size_);
    mapping_stats_timer_ = this->create_wall_timer(std::chrono::seconds(5), std::bind(&VineSLAMLocalization::publishMappingStats, this));
  }

  // Timer for periodic map visualization
  map_publish_timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() { publishMaps(this->now()); });

  RCLCPP_INFO(this->get_logger(), "ROS interface initialized");
}

void VineSLAMLocalization::loadTopologicalMap()
{
  try
  {
    RCLCPP_INFO(this->get_logger(), "Loading localization map from: %s", core_params_.topological_map_input_file_.c_str());

    map_ = std::make_unique<vineslam_core::TopologicalMap>(core_params_);

    if (config_.enable_mapping_)
    {
      createTopologicalMap();

      // Allocate memory for the localization and mapping interface structure
      map_interface_ = std::make_unique<vineslam_core::LocalizationMappingInterface>(map_->graph_vertexes_.size());

      // Initialize topological time. NOTE: This could take some time
      RCLCPP_INFO(this->get_logger(), "Initializing topologicalm map");
      map_->polar2Enu(geodetic_converter_.get());
      map_->init(0.0, map_interface_.get(), false);
      map_->init_function_called_ = true;
      RCLCPP_INFO(this->get_logger(), "DONE! Topological map is ready");
    }
    else
    {
      // TODO: Load map based on your TopologicalMap serialization
    }

    // Initialize LiDAR measurement model
    if (map_)
    {
      lidar_model_ = std::make_shared<vineslam_core::LiDARMeasurementModel>(lidar_config_, map_.get());
      RCLCPP_INFO(this->get_logger(), "LiDAR measurement model initialized (GPU: %s, Simple weights: %s)", lidar_config_.use_gpu_ ? "ON" : "OFF", lidar_config_.use_simple_weights_ ? "ON" : "OFF");
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Failed to load map, LiDAR localization disabled");
      lidar_config_.use_lidar_ = false;
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error loading localization map: %s", e.what());
    lidar_config_.use_lidar_ = false;
  }
}

void VineSLAMLocalization::createTopologicalMap()
{
  double orig_x, orig_y;
  std::string datum_utm_zone;
  vineslam_core::Geodetic::polar2utm(gnss_config_.datum_latitude_, gnss_config_.datum_longitude_, orig_x, orig_y, datum_utm_zone);

  std::vector<vineslam_core::Node> vertexes;
  int i = 0;
  for (float xx = -core_params_.topological_map_dim_x_ / 2.; xx < core_params_.topological_map_dim_x_ / 2.;)
  {
    for (float yy = -core_params_.topological_map_dim_y_ / 2.; yy < core_params_.topological_map_dim_y_ / 2.;)
    {
      // Find square vertexes
      double square_lat1, square_lon1;
      double x1 = orig_x + (xx + 0.);
      double y1 = orig_y - (yy + 0.);
      vineslam_core::Geodetic::utm2polar(x1, y1, datum_utm_zone, square_lat1, square_lon1);

      double square_lat2, square_lon2;
      double x2 = orig_x + (xx + 0.);
      double y2 = orig_y - (yy + core_params_.topological_map_dim_square_size_);
      vineslam_core::Geodetic::utm2polar(x2, y2, datum_utm_zone, square_lat2, square_lon2);

      double square_lat3, square_lon3;
      double x3 = orig_x + (xx + core_params_.topological_map_dim_square_size_);
      double y3 = orig_y - (yy + core_params_.topological_map_dim_square_size_);
      vineslam_core::Geodetic::utm2polar(x3, y3, datum_utm_zone, square_lat3, square_lon3);

      double square_lat4, square_lon4;
      double x4 = orig_x + (xx + core_params_.topological_map_dim_square_size_);
      double y4 = orig_y - (yy + 0.);
      vineslam_core::Geodetic::utm2polar(x4, y4, datum_utm_zone, square_lat4, square_lon4);

      double center_lat, center_lon;
      double x5 = orig_x + (xx + core_params_.topological_map_dim_square_size_ / 2.);
      double y5 = orig_y - (yy + core_params_.topological_map_dim_square_size_ / 2.);
      vineslam_core::Geodetic::utm2polar(x5, y5, datum_utm_zone, center_lat, center_lon);

      vineslam_core::Node v;
      v.aligned_rectangle_.resize(2);
      v.rectangle_.resize(4);
      v.index_ = i++;
      v.center_.x_ = x1 + core_params_.topological_map_dim_square_size_ / 2.;
      v.center_.y_ = y1 + core_params_.topological_map_dim_square_size_ / 2.;
      v.center_.lat_ = center_lat;
      v.center_.lon_ = center_lon;
      v.aligned_rectangle_[0].x_ = 0;
      v.aligned_rectangle_[0].y_ = 0;
      v.aligned_rectangle_[1].x_ = 0;
      v.aligned_rectangle_[1].y_ = 0;
      v.aligned_rectangle_[0].lat_ = 0;
      v.aligned_rectangle_[0].lon_ = 0;
      v.aligned_rectangle_[1].lat_ = 0;
      v.aligned_rectangle_[1].lon_ = 0;
      v.rectangle_[0].x_ = 0;
      v.rectangle_[0].y_ = 0;
      v.rectangle_[1].x_ = 0;
      v.rectangle_[1].y_ = 0;
      v.rectangle_[2].x_ = 0;
      v.rectangle_[2].y_ = 0;
      v.rectangle_[3].x_ = 0;
      v.rectangle_[3].y_ = 0;
      v.rectangle_[0].lat_ = square_lat1;
      v.rectangle_[0].lon_ = square_lon1;
      v.rectangle_[1].lat_ = square_lat2;
      v.rectangle_[1].lon_ = square_lon2;
      v.rectangle_[2].lat_ = square_lat3;
      v.rectangle_[2].lon_ = square_lon3;
      v.rectangle_[3].lat_ = square_lat4;
      v.rectangle_[3].lon_ = square_lon4;
      v.rectangle_orientation_ = 0.;

      vertexes.push_back(v);

      yy += core_params_.topological_map_dim_square_size_;
    }
    xx += core_params_.topological_map_dim_square_size_;
  }

  // Insert vertexes into the graph
  for (const auto& v : vertexes)
  {
    vineslam_core::vertex_t u = boost::add_vertex(v, map_->map_);
    map_->graph_vertexes_.push_back(u);
  }
  map_->active_nodes_ref_.resize(map_->graph_vertexes_.size());

  // Create directories for map saving
  std::experimental::filesystem::create_directories(core_params_.grid_map_files_folder_);
  std::experimental::filesystem::create_directories(core_params_.map_output_folder_);

  // Write topological map to file
  vineslam_core::TopologicalMapWriter topological_map_writer(core_params_);
  topological_map_writer.write(core_params_, map_.get());
}

void VineSLAMLocalization::initializeFeatureMapper()
{
  try
  {
    // Create global map for mapping
    if (map_)
    {
      feature_mapper_ = std::make_unique<vineslam_core::FeatureMapper>(mapper_config_);
      RCLCPP_INFO(this->get_logger(), "Feature mapper initialized (Corner threshold: %.3f, Planar threshold: %.3f)", mapper_config_.corner_correspondence_threshold_, mapper_config_.planar_correspondence_threshold_);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Failed to create global map, feature mapping disabled");
      config_.enable_mapping_ = false;
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error initializing feature mapper: %s", e.what());
    config_.enable_mapping_ = false;
  }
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
    gnss_pose.header.frame_id = core_params_.world_frame_id_;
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

  // Perform mapping if enabled
  if (config_.enable_mapping_ && has_lidar_features_)
  {
    performMapping();
  }

  // Update timing statistics
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  updateProcessingStats(duration.count() / 1000.0);

  // Publish odometry for visualization
  nav_msgs::msg::Odometry odom_msg = poseToOdometryMsg(current_odom);
  odom_msg.header.stamp = this->now();
  odom_msg.header.frame_id = core_params_.world_frame_id_;
  odom_msg.child_frame_id = core_params_.base_frame_id_;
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
  has_lidar_features_ = true;
  has_new_lidar_features_ = true;
}

void VineSLAMLocalization::planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToPlanars(msg, latest_planars_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars point cloud");
    return;
  }
  has_lidar_features_ = true;
  has_new_lidar_features_ = true;
}

void VineSLAMLocalization::planarsLessFlatCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToPlanars(msg, latest_planars_less_flat_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars_less_flat point cloud");
    return;
  }
  has_lidar_features_ = true;
  has_new_lidar_features_ = true;
}

void VineSLAMLocalization::groundPlaneCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToGroundPlane(msg, latest_ground_plane_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert ground plane point cloud");
    return;
  }
  has_lidar_features_ = true;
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

  // ===== PREDICT STEP =====
  particle_filter_->predict(odom_increment);

  // ===== CLEAR AND ADD MEASUREMENT MODELS =====
  particle_filter_->clearMeasurementModels();

  // Add IMU measurement model
  if (imu_model_->hasValidData() && has_new_imu_data_)
  {
    particle_filter_->addMeasurementModel(imu_model_);
    has_new_imu_data_ = false;
  }

  // Add GNSS measurement model
  if (gnss_model_->hasValidData() && has_new_gnss_data_)
  {
    particle_filter_->addMeasurementModel(gnss_model_);
    has_new_gnss_data_ = false;
  }

  // ===== ADD LIDAR MEASUREMENT MODEL =====
  if (lidar_config_.use_lidar_ && lidar_model_ && has_new_lidar_features_ && map_->is_initialized_)
  {
    // Update features in the LiDAR model
    lidar_model_->updateFeatures(latest_corners_, latest_planars_);

    // Prepara topological_map for localization STEP
    vineslam_core::Pose estimated_pose = particle_filter_->getEstimatedPose();
    map_->getActiveNodes(estimated_pose);

    // Add to particle filter
    if (lidar_model_->hasValidData())
    {
      particle_filter_->addMeasurementModel(lidar_model_);
      has_new_lidar_features_ = false;

      RCLCPP_DEBUG(this->get_logger(), "LiDAR measurement model added (corners: %zu, planars: %zu)", latest_corners_.size(), latest_planars_.size());
    }
  }

  // ===== UPDATE STEP =====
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
// FEATURE MAPPING
// ============================================================================

void VineSLAMLocalization::performMapping()
{
  if (!config_.enable_mapping_ || !feature_mapper_ || !map_)
  {
    return;
  }

  if (!has_lidar_features_)
  {
    return;
  }

  try
  {
    // Use estimated pose instead of odometry for more accurate mapping
    vineslam_core::Pose estimated_pose = particle_filter_->getEstimatedPose();

    // Map features into global map
    bool success = feature_mapper_->mapFeatures(estimated_pose, latest_corners_, latest_planars_, *map_);

    if (!success)
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Feature mapping failed");
    }
    else
    {
      RCLCPP_DEBUG(this->get_logger(), "Mapped %zu corners and %zu planars", latest_corners_.size(), latest_planars_.size());
    }

    // Clear features after mapping (they're already used for localization)
    has_lidar_features_ = false;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error during feature mapping: %s", e.what());
  }
}

void VineSLAMLocalization::publishMappingStats()
{
  if (!feature_mapper_ || !mapping_stats_publisher_)
  {
    return;
  }

  const auto& stats = feature_mapper_->getStats();

  // Create JSON string
  std::ostringstream json;
  json << std::fixed << std::setprecision(0);
  json << "{";
  json << "\"corners\":{";
  json << "\"processed\":" << stats.corners_processed_ << ",";
  json << "\"inserted\":" << stats.corners_inserted_ << ",";
  json << "\"updated\":" << stats.corners_updated_ << ",";
  json << "\"rejected\":" << stats.corners_rejected_;
  json << "},";
  json << "\"planars\":{";
  json << "\"processed\":" << stats.planars_processed_ << ",";
  json << "\"inserted\":" << stats.planars_inserted_ << ",";
  json << "\"updated\":" << stats.planars_updated_ << ",";
  json << "\"rejected\":" << stats.planars_rejected_;
  json << "},";
  json << "\"map_queries\":{";
  json << "\"total\":" << stats.total_map_queries_ << ",";
  json << "\"failed\":" << stats.failed_map_queries_;
  json << "}";
  json << "}";

  std_msgs::msg::String msg;
  msg.data = json.str();
  mapping_stats_publisher_->publish(msg);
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
  pose_msg.header.frame_id = core_params_.world_frame_id_;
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
  pose_msg.header.frame_id = core_params_.world_frame_id_;
  pose_msg.pose = poseToGeometryMsg(pose);

  path_msg_.header.stamp = timestamp;
  path_msg_.header.frame_id = core_params_.world_frame_id_;
  path_msg_.poses.push_back(pose_msg);

  path_publisher_->publish(path_msg_);
}

void VineSLAMLocalization::publishParticles(const rclcpp::Time& timestamp)
{
  const auto& particles = particle_filter_->getParticlesRef();

  geometry_msgs::msg::PoseArray particles_msg;
  particles_msg.header.stamp = timestamp;
  particles_msg.header.frame_id = core_params_.world_frame_id_;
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
  transform_msg.header.frame_id = core_params_.base_frame_id_;
  transform_msg.child_frame_id = core_params_.world_frame_id_;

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

void VineSLAMLocalization::publishMaps(const rclcpp::Time& timestamp)
{
  if (!map_ || !config_.enable_mapping_)
  {
    return;
  }

  try
  {
    // ========================================================================
    // Publish Corner Features Map
    // ========================================================================
    if (corners_map_publisher_)
    {
      std::vector<vineslam_core::Corner> all_corners = map_->getCorners();

      sensor_msgs::msg::PointCloud2 corners_msg;
      corners_msg.header.stamp = timestamp;
      corners_msg.header.frame_id = core_params_.world_frame_id_;

      if (!all_corners.empty())
      {
        // Define fields
        sensor_msgs::PointCloud2Modifier modifier(corners_msg);
        modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);

        modifier.resize(all_corners.size());

        // Create iterators
        sensor_msgs::PointCloud2Iterator<float> iter_x(corners_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(corners_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(corners_msg, "z");
        sensor_msgs::PointCloud2Iterator<float> iter_intensity(corners_msg, "intensity");

        // Fill data
        for (const auto& corner : all_corners)
        {
          *iter_x = corner.pos_.x_;
          *iter_y = corner.pos_.y_;
          *iter_z = corner.pos_.z_;
          *iter_intensity = corner.pos_.intensity_;

          ++iter_x;
          ++iter_y;
          ++iter_z;
          ++iter_intensity;
        }
      }

      corners_map_publisher_->publish(corners_msg);
    }

    // ========================================================================
    // Publish Planar Features Map
    // ========================================================================
    if (planars_map_publisher_)
    {
      std::vector<vineslam_core::Planar> all_planars = map_->getPlanars();

      sensor_msgs::msg::PointCloud2 planars_msg;
      planars_msg.header.stamp = timestamp;
      planars_msg.header.frame_id = core_params_.world_frame_id_;

      if (!all_planars.empty())
      {
        // Define fields with normals
        sensor_msgs::PointCloud2Modifier modifier(planars_msg);
        modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);

        modifier.resize(all_planars.size());

        // Create iterators
        sensor_msgs::PointCloud2Iterator<float> iter_x(planars_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(planars_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(planars_msg, "z");
        sensor_msgs::PointCloud2Iterator<float> iter_intensity(planars_msg, "intensity");

        // Fill data
        for (const auto& planar : all_planars)
        {
          *iter_x = planar.pos_.x_;
          *iter_y = planar.pos_.y_;
          *iter_z = planar.pos_.z_;
          *iter_intensity = planar.pos_.intensity_;

          ++iter_x;
          ++iter_y;
          ++iter_z;
          ++iter_intensity;
        }
      }

      planars_map_publisher_->publish(planars_msg);
    }

    // ========================================================================
    // Publish Topological Map Structure
    // ========================================================================
    if (topological_map_publisher_)
    {
      visualization_msgs::msg::MarkerArray marker_array;

      // Define marker templates
      visualization_msgs::msg::Marker circle;
      circle.header.stamp = timestamp;
      circle.header.frame_id = core_params_.world_frame_id_;
      circle.ns = "circles";
      circle.type = visualization_msgs::msg::Marker::SPHERE;
      circle.action = visualization_msgs::msg::Marker::ADD;
      circle.scale.x = 0.8;
      circle.scale.y = 0.8;
      circle.scale.z = 0.8;
      circle.pose.orientation.w = 1.0;
      circle.color.r = 0.0f;
      circle.color.g = 0.0f;
      circle.color.b = 1.0f;
      circle.color.a = 1.0f;

      visualization_msgs::msg::Marker line_strip;
      line_strip.header.stamp = timestamp;
      line_strip.header.frame_id = core_params_.world_frame_id_;
      line_strip.ns = "lines";
      line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line_strip.action = visualization_msgs::msg::Marker::ADD;

      visualization_msgs::msg::Marker aligned_line_strip;
      aligned_line_strip.header.stamp = timestamp;
      aligned_line_strip.header.frame_id = core_params_.world_frame_id_;
      aligned_line_strip.ns = "aligned_lines";
      aligned_line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
      aligned_line_strip.action = visualization_msgs::msg::Marker::ADD;

      int id = 0;
      std::vector<int> connections;

      // Iterate through graph vertices
      for (size_t i = 0; i < map_->graph_vertexes_.size(); i++)
      {
        auto vertex = map_->graph_vertexes_[i];

        // Draw circle at vertex center
        circle.id = id++;
        circle.pose.position.x = map_->map_[vertex].center_.x_;
        circle.pose.position.y = map_->map_[vertex].center_.y_;
        circle.pose.position.z = 0.0;

        // Draw rectangle boundaries
        line_strip.id = id++;
        geometry_msgs::msg::Point c1, c2, c3, c4;
        c1.x = map_->map_[vertex].rectangle_[0].x_;
        c1.y = map_->map_[vertex].rectangle_[0].y_;
        c1.z = 0.0;
        c2.x = map_->map_[vertex].rectangle_[1].x_;
        c2.y = map_->map_[vertex].rectangle_[1].y_;
        c2.z = 0.0;
        c3.x = map_->map_[vertex].rectangle_[2].x_;
        c3.y = map_->map_[vertex].rectangle_[2].y_;
        c3.z = 0.0;
        c4.x = map_->map_[vertex].rectangle_[3].x_;
        c4.y = map_->map_[vertex].rectangle_[3].y_;
        c4.z = 0.0;

        line_strip.points.push_back(c1);
        line_strip.points.push_back(c2);
        line_strip.points.push_back(c3);
        line_strip.points.push_back(c4);
        line_strip.points.push_back(c1);

        // Color based on node status
        bool is_active = (std::find(map_->active_nodes_vertexes_.begin(), map_->active_nodes_vertexes_.end(), vertex) != map_->active_nodes_vertexes_.end());

        bool is_allocated = (std::find(map_->allocated_nodes_vertexes_.begin(), map_->allocated_nodes_vertexes_.end(), vertex) != map_->allocated_nodes_vertexes_.end());

        if (!is_active)
        {
          // Inactive node - grey
          line_strip.color.r = 0.3f;
          line_strip.color.g = 0.5f;
          line_strip.color.b = static_cast<float>(i) / static_cast<float>(map_->graph_vertexes_.size());
          line_strip.color.a = 0.9f;
          line_strip.scale.x = 0.3;
        }
        else if (!is_allocated)
        {
          // Active but not allocated - red
          line_strip.color.r = 1.0f;
          line_strip.color.g = 0.0f;
          line_strip.color.b = 0.0f;
          line_strip.color.a = 1.0f;
          line_strip.scale.x = 0.5;
        }
        else
        {
          // Active and allocated - green
          line_strip.color.r = 0.0f;
          line_strip.color.g = 1.0f;
          line_strip.color.b = 0.0f;
          line_strip.color.a = 1.0f;
          line_strip.scale.x = 0.5;
        }

        // Save markers
        marker_array.markers.push_back(circle);
        marker_array.markers.push_back(line_strip);

        // Clear for next iteration
        line_strip.points.clear();

        // Draw connections between adjacent nodes
        std::vector<uint32_t> adj_list;
        map_->getAdjacentList(vertex, &adj_list);

        for (auto adjacent_vertex : adj_list)
        {
          // Avoid drawing the same connection twice
          int v1_index = map_->map_[adjacent_vertex].index_;
          int v2_index = map_->map_[vertex].index_;
          int connection = std::stoi(std::to_string(std::min(v1_index, v2_index)) + std::to_string(std::max(v1_index, v2_index)));

          if (std::find(connections.begin(), connections.end(), connection) == connections.end())
          {
            connections.push_back(connection);

            line_strip.id = id++;
            geometry_msgs::msg::Point v1, v2;
            v1.x = map_->map_[adjacent_vertex].center_.x_;
            v1.y = map_->map_[adjacent_vertex].center_.y_;
            v1.z = 0.0;
            v2.x = map_->map_[vertex].center_.x_;
            v2.y = map_->map_[vertex].center_.y_;
            v2.z = 0.0;

            line_strip.points.push_back(v1);
            line_strip.points.push_back(v2);

            line_strip.color.r = 1.0f;
            line_strip.color.g = 1.0f;
            line_strip.color.b = 0.0f;
            line_strip.color.a = 0.6f;
            line_strip.scale.x = 0.2;

            marker_array.markers.push_back(line_strip);
            line_strip.points.clear();
          }
        }
      }

      topological_map_publisher_->publish(marker_array);
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error publishing maps: %s", e.what());
  }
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
