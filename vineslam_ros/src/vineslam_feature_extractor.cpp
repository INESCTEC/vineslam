#include <vineslam_ros/vineslam_feature_extractor.h>

#include <iomanip>
#include <sstream>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <cmath>
#include <map>

namespace vineslam_ros
{

VineSLAMFeatureExtractor::VineSLAMFeatureExtractor(const rclcpp::NodeOptions& node_options) : rclcpp::Node("vineslam_feature_extractor", node_options)
{
  RCLCPP_INFO(this->get_logger(), "Initializing VineSLAM FeatureExtractor Component...");

  // Load parameters first
  loadParameters();

  // Initialize components in order
  initializeTransforms();
  initializeCore();
  initializeRosInterface();

  RCLCPP_INFO(this->get_logger(), "VineSLAM FeatureExtractor Component initialized successfully");
  RCLCPP_INFO(this->get_logger(), "LiDAR Type: %s", core_params_.lidar_type_.c_str());
}

void VineSLAMFeatureExtractor::loadParameters()
{
  // Frame configuration
  this->declare_parameter("world_frame_id", "map");
  this->get_parameter("world_frame_id", core_params_.world_frame_id_);

  this->declare_parameter("base_frame_id", "base_link");
  this->get_parameter("base_frame_id", core_params_.base_frame_id_);

  this->declare_parameter("lidar_frame_id", "lidar");
  this->get_parameter("lidar_frame_id", core_params_.lidar_frame_id_);

  // LiDAR configuration
  this->declare_parameter("lidar_type", "Velodyne");
  this->get_parameter("lidar_type", core_params_.lidar_type_);

  // Core parameters (basic ones for now)
  this->declare_parameter("robot_dimensions.x", 1.0);
  this->get_parameter("robot_dimensions.x", core_params_.robot_dim_x_);

  this->declare_parameter("robot_dimensions.y", 1.0);
  this->get_parameter("robot_dimensions.y", core_params_.robot_dim_y_);

  this->declare_parameter("robot_dimensions.z", 1.0);
  this->get_parameter("robot_dimensions.z", core_params_.robot_dim_z_);

  // LeGO-LOAM feature sets for the scan-to-map step (v3 S4): less-sharp edges and outlier cloud
  this->declare_parameter("features.lego_sets", lego_sets_);
  this->get_parameter("features.lego_sets", lego_sets_);
  RCLCPP_INFO(this->get_logger(), "features.lego_sets: %s", lego_sets_ ? "true (also publishing vineslam/features/corners_less_sharp, outliers and less_flat_lego; LeGO-LOAM ground mask)" : "false");

  // Ring of each point: from the elevation (v2) or from the cloud, with the geometry measured
  this->declare_parameter("lidar.ring_source", ring_source_param_);
  this->get_parameter("lidar.ring_source", ring_source_param_);
  this->declare_parameter("lidar.ground_max_elevation", ground_max_elevation_deg_);
  this->get_parameter("lidar.ground_max_elevation", ground_max_elevation_deg_);
  RCLCPP_INFO(this->get_logger(), "lidar.ring_source: %s (ground rings below %.1f deg)", ring_source_param_.c_str(), ground_max_elevation_deg_);

  // Deskewing (motion compensation during the scan)
  this->declare_parameter("lidar.deskew", deskew_enabled_);
  this->get_parameter("lidar.deskew", deskew_enabled_);
  this->declare_parameter("lidar.point_time_field", point_time_field_);
  this->get_parameter("lidar.point_time_field", point_time_field_);
  this->declare_parameter("lidar.point_time_unit", point_time_unit_);
  this->get_parameter("lidar.point_time_unit", point_time_unit_);
  this->declare_parameter("lidar.point_time_reference", point_time_reference_);
  this->get_parameter("lidar.point_time_reference", point_time_reference_);
  this->declare_parameter("lidar.scan_period", scan_period_);
  this->get_parameter("lidar.scan_period", scan_period_);
  std::string rotation_direction = rotation_clockwise_ ? "cw" : "ccw";
  this->declare_parameter("lidar.rotation_direction", rotation_direction);
  this->get_parameter("lidar.rotation_direction", rotation_direction);
  rotation_clockwise_ = (rotation_direction != "ccw");
  this->declare_parameter("lidar.stamp_at_scan_end", stamp_at_scan_end_);
  this->get_parameter("lidar.stamp_at_scan_end", stamp_at_scan_end_);
  RCLCPP_INFO(this->get_logger(), "lidar.deskew: %s (point time field: %s, unit: %s, reference: %s; azimuth fallback: period %.3f s, %s, stamp at scan %s)", deskew_enabled_ ? "true" : "false", point_time_field_.c_str(), point_time_unit_.c_str(),
              point_time_reference_.c_str(), scan_period_, rotation_clockwise_ ? "cw" : "ccw", stamp_at_scan_end_ ? "end" : "start");

  vineslam_core::AttitudeEstimatorConfig bias_config;
  bias_config.estimate_gyro_bias_ = true;
  gyro_bias_estimator_ = vineslam_core::AttitudeEstimator(bias_config);

  // Enable LiDAR features by default  // TODO (André Aguiar): this should go to the parameters
  core_params_.use_lidar_features_ = true;
  core_params_.use_ground_plane_ = true;
  core_params_.use_vertical_planes_ = false;  // Disable for now to keep it simple

  RCLCPP_INFO(this->get_logger(), "Parameters loaded successfully");
}

void VineSLAMFeatureExtractor::initializeTransforms()
{
  // Initialize TF2 buffer and listener
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  RCLCPP_INFO(this->get_logger(), "Transform system initialized");
}

void VineSLAMFeatureExtractor::initializeRosInterface()
{
  // Try to get lidar->base_link transform with retries
  initializeLidarToBaseTransform();

  // Create subscriber
  if (deskew_enabled_)
  {
    // Optional motion sources for the deskewer; whatever is available is used
    imu_subscriber_ = this->create_subscription<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS(), std::bind(&VineSLAMFeatureExtractor::imuCallback, this, std::placeholders::_1));
    odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>("odom", config_.queue_size_, std::bind(&VineSLAMFeatureExtractor::odomCallback, this, std::placeholders::_1));

    Eigen::Isometry3d base_to_lidar = Eigen::Isometry3d::Identity();
    for (int i = 0; i < 3; ++i)
    {
      for (int j = 0; j < 3; ++j)
      {
        base_to_lidar.linear()(i, j) = lidar_to_base_tf_.R_array_[3 * i + j];
      }
      base_to_lidar.translation()(i) = lidar_to_base_tf_.t_array_[i];
    }
    deskewer_.setBaseToSensor(base_to_lidar);
  }

  lidar_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("lidar_points", config_.queue_size_, std::bind(&VineSLAMFeatureExtractor::pointCloudCallback, this, std::placeholders::_1));

  // Create publishers
  corners_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/corners", config_.queue_size_);
  planars_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/planars", config_.queue_size_);
  planars_less_flat_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/planars_less_flat", config_.queue_size_);
  ground_plane_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/ground_plane", config_.queue_size_);
  if (lego_sets_)
  {
    corners_less_sharp_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/corners_less_sharp", config_.queue_size_);
    outliers_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/outliers", config_.queue_size_);
    less_flat_lego_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/less_flat_lego", config_.queue_size_);
  }
  stats_publisher_ = this->create_publisher<std_msgs::msg::String>("vineslam/features/stats", config_.queue_size_);

  RCLCPP_INFO(this->get_logger(), "ROS interface initialized");
}

void VineSLAMFeatureExtractor::initializeCore()
{
  try
  {
    // Create LiDAR processor using factory function
    lidar_processor_ = vineslam_core::createLidarProcessor(core_params_, core_params_.lidar_type_);

    if (!lidar_processor_)
    {
      throw std::runtime_error("Failed to create LiDAR processor for type: " + core_params_.lidar_type_);
    }
    lidar_processor_->setLegoSets(lego_sets_);

    RCLCPP_INFO(this->get_logger(), "Core processing components initialized");
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize core components: %s", e.what());
    throw;
  }
}

void VineSLAMFeatureExtractor::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  auto start_time = std::chrono::high_resolution_clock::now();

  // Ring source, resolved on the first cloud
  if (!ring_source_resolved_)
  {
    bool has_ring_field = false;
    for (const auto& f : msg->fields)
    {
      has_ring_field |= f.name == "ring";
    }
    bool ok = true;
    ring_source_ = vineslam_core::resolveRingSource(ring_source_param_, has_ring_field, msg->height, ok);
    const char* names[3] = { "elevation", "field", "organized" };
    if (!ok)
    {
      RCLCPP_ERROR(this->get_logger(), "lidar.ring_source '%s' not available in this cloud (ring field: %s, height %u): using the elevation", ring_source_param_.c_str(), has_ring_field ? "yes" : "no", msg->height);
    }
    RCLCPP_INFO(this->get_logger(), "Ring source: %s (cloud %u x %u, ring field: %s)", names[static_cast<int>(ring_source_)], msg->height, msg->width, has_ring_field ? "yes" : "no");
    ring_source_resolved_ = true;
  }
  const bool by_ring = ring_source_ != vineslam_core::RingSource::ELEVATION;

  // Convert ROS2 PointCloud2 to internal format
  std::vector<vineslam_core::Point> points;
  std::vector<int> rings;
  if (!(deskew_enabled_ ? convertAndDeskewPointCloud(msg, points, by_ring ? &rings : nullptr) : convertPointCloud(msg, points, by_ring ? &rings : nullptr)))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert point cloud");
    return;
  }
  if (by_ring && rings.size() != points.size())
  {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Could not read the ring of every point: scan skipped");
    return;
  }
  // Ring geometry measured on the first scans (features start once it is known)
  if (by_ring && !ring_geometry_set_)
  {
    ring_calibrator_.add(points, rings);
    if (!ring_calibrator_.ready())
    {
      return;
    }
    const vineslam_core::RingGeometry geometry = ring_calibrator_.geometry(static_cast<float>(ground_max_elevation_deg_ * M_PI / 180.0));
    // Organized cloud: the larger dimension is the azimuth; ring field: the per-model columns
    const int columns = ring_source_ == vineslam_core::RingSource::ORGANIZED ? static_cast<int>(std::max(msg->height, msg->width)) : lidar_processor_->getConfig().range_config_.horizontal_scans_;
    lidar_processor_->setRingGeometry(geometry, columns);
    std::ostringstream elevations;
    elevations << std::fixed << std::setprecision(1);
    for (float e : geometry.elevations_)
    {
      elevations << " " << e * 180.0 / M_PI;
    }
    RCLCPP_INFO(this->get_logger(), "Ring geometry: %d rings x %d columns, %d ground rows (below %.1f deg), mean spacing %.2f deg; elevations bottom to top [deg]:%s", geometry.rings_, columns, geometry.ground_rows_, ground_max_elevation_deg_,
                geometry.ang_res_y_ * 180.0 / M_PI, elevations.str().c_str());
    ring_geometry_set_ = true;
  }

  if (points.empty())
  {
    RCLCPP_WARN(this->get_logger(), "Received empty point cloud");
    return;
  }

  // Process point cloud through VineSLAM core
  std::vector<vineslam_core::Corner> corners;
  std::vector<vineslam_core::Planar> planars;
  std::vector<vineslam_core::Planar> planars_less_flat;
  vineslam_core::SemiPlane ground_plane;

  static const std::vector<int> no_rings;
  vineslam_core::LegoFeatureSets lego;
  bool success = lidar_processor_->extractFeatures(points, by_ring ? rings : no_rings, corners, planars, planars_less_flat, ground_plane, lego_sets_ ? &lego : nullptr);

  if (!success)
  {
    RCLCPP_WARN(this->get_logger(), "Feature extraction failed");
    return;
  }

  // Transform features to base_link frame before publishing
  if (has_lidar_to_base_tf_)
  {
    transformFeaturesToBaseLink(corners, planars, planars_less_flat, ground_plane);
    for (auto& corner : lego.less_sharp_)
    {
      corner.pos_ = corner.pos_ * lidar_to_base_tf_;
    }
    for (auto& p : lego.outliers_)
    {
      p = p * lidar_to_base_tf_;
    }
    for (auto& planar : lego.less_flat_)
    {
      planar.pos_ = planar.pos_ * lidar_to_base_tf_;
    }
  }

  // Convert and publish results
  sensor_msgs::msg::PointCloud2 corners_msg, planars_msg, planars_less_flat_msg, ground_msg;

  // Publish corner features
  cornersToPointCloud(corners, corners_msg, core_params_.base_frame_id_, msg->header.stamp);
  corners_publisher_->publish(corners_msg);

  // Publish planar features
  planarsToPointCloud(planars, planars_msg, core_params_.base_frame_id_, msg->header.stamp);
  planars_publisher_->publish(planars_msg);

  // Publish planar features
  planarsToPointCloud(planars_less_flat, planars_less_flat_msg, core_params_.base_frame_id_, msg->header.stamp);
  planars_less_flat_publisher_->publish(planars_less_flat_msg);

  // Publish ground plane points
  groundPlaneToPointCloud(ground_plane, ground_msg, core_params_.base_frame_id_, msg->header.stamp);
  ground_plane_publisher_->publish(ground_msg);

  // LeGO-LOAM feature sets, before the stats so that a subscriber has every part of the scan
  if (lego_sets_)
  {
    sensor_msgs::msg::PointCloud2 less_sharp_msg, outliers_msg, less_flat_lego_msg;
    planarsToPointCloud(lego.less_flat_, less_flat_lego_msg, core_params_.base_frame_id_, msg->header.stamp);
    less_flat_lego_publisher_->publish(less_flat_lego_msg);
    cornersToPointCloud(lego.less_sharp_, less_sharp_msg, core_params_.base_frame_id_, msg->header.stamp);
    corners_less_sharp_publisher_->publish(less_sharp_msg);
    vineslam_core::SemiPlane outliers;
    outliers.points_ = std::move(lego.outliers_);
    groundPlaneToPointCloud(outliers, outliers_msg, core_params_.base_frame_id_, msg->header.stamp);
    outliers_publisher_->publish(outliers_msg);
  }

  // Calculate processing time and update statistics
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  double processing_time = duration.count() / 1000.0;  // Convert to milliseconds

  // Publish feature extraction stats
  std::ostringstream json;
  json << std::fixed << std::setprecision(0);
  json << "{";
  json << "\"corners\": " << corners.size() << ", ";
  json << "\"planars\": " << planars.size() << ", ";
  json << "\"planars_less_flat\": " << planars_less_flat.size() << ", ";
  json << "\"ground_points\": " << ground_plane.points_.size() << ", ";
  json << "\"deskew\": \"" << deskew_status_ << "\"";
  json << "}";

  std_msgs::msg::String stats_msg;
  stats_msg.data = json.str();
  stats_publisher_->publish(stats_msg);
}

bool VineSLAMFeatureExtractor::readRings(const sensor_msgs::msg::PointCloud2& msg, std::vector<int>& rings)
{
  const size_t n = static_cast<size_t>(msg.width) * msg.height;
  rings.assign(n, -1);
  if (ring_source_ == vineslam_core::RingSource::ORGANIZED)
  {
    // The rings are the smaller dimension; their memory layout is detected on the first cloud (the
    // header does not tell it: the Robosense of the vineyard dataset B bags says 32 x 1800 but stores the 32
    // rings of each firing one after the other)
    const int ring_count = static_cast<int>(std::min(msg.height, msg.width));
    if (!organized_layout_known_)
    {
      std::vector<vineslam_core::Point> all;
      all.reserve(n);
      sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");
      for (; ix != ix.end(); ++ix, ++iy, ++iz)
      {
        all.emplace_back(*ix, *iy, *iz);
      }
      float spread_slowest = 0.0f, spread_fastest = 0.0f;
      organized_layout_ = vineslam_core::detectOrganizedLayout(all, ring_count, spread_slowest, spread_fastest);
      organized_layout_known_ = true;
      RCLCPP_INFO(this->get_logger(), "Organized cloud layout: %d rings, %s (within-ring elevation spread: ring-slowest %.2f deg, ring-fastest %.2f deg)", ring_count,
                  organized_layout_ == vineslam_core::OrganizedLayout::RING_FASTEST ? "ring = index % rings" : "ring = index / columns", spread_slowest * 180.0 / M_PI, spread_fastest * 180.0 / M_PI);
    }
    for (size_t i = 0; i < n; ++i)
    {
      rings[i] = vineslam_core::organizedRing(i, n, ring_count, organized_layout_);
    }
    return msg.height > 1;
  }
  if (ring_source_ == vineslam_core::RingSource::FIELD)
  {
    for (const auto& f : msg.fields)
    {
      if (f.name == "ring")
      {
        std::vector<double> values;
        if (!vineslam_core::readScalarField(msg.data.data(), msg.data.size(), n, msg.point_step, { f.name, f.offset, f.datatype }, msg.is_bigendian, values))
        {
          return false;
        }
        for (size_t i = 0; i < n; ++i)
        {
          rings[i] = static_cast<int>(values[i]);
        }
        return true;
      }
    }
  }
  return false;
}

bool VineSLAMFeatureExtractor::convertPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Point>& points, std::vector<int>* rings)
{
  std::vector<int> all_rings;
  if (rings)
  {
    rings->clear();
    if (!readRings(*msg, all_rings))
    {
      rings = nullptr;
    }
  }
  try
  {
    // Create iterators for x, y, z fields
    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    points.clear();
    points.reserve(msg->width * msg->height);

    // Convert each point
    size_t i = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++i)
    {
      // Check for finite values
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        points.emplace_back(*iter_x, *iter_y, *iter_z);
        if (rings)
        {
          rings->push_back(all_rings[i]);
        }
      }
    }

    return !points.empty();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting point cloud: %s", e.what());
    return false;
  }
}

bool VineSLAMFeatureExtractor::convertAndDeskewPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Point>& points, std::vector<int>* rings)
{
  std::vector<int> all_rings;
  if (rings)
  {
    rings->clear();
    if (!readRings(*msg, all_rings))
    {
      rings = nullptr;
    }
  }
  std::vector<vineslam_core::PointFieldInfo> fields;
  for (const auto& f : msg->fields)
  {
    fields.push_back({ f.name, f.offset, f.datatype });
  }
  const size_t n = static_cast<size_t>(msg->width) * msg->height;
  vineslam_core::PointFieldInfo fx, fy, fz;
  std::vector<double> x, y, z;
  if (!vineslam_core::selectPointTimeField(fields, "x", fx) || !vineslam_core::selectPointTimeField(fields, "y", fy) || !vineslam_core::selectPointTimeField(fields, "z", fz) ||
      !vineslam_core::readScalarField(msg->data.data(), msg->data.size(), n, msg->point_step, fx, msg->is_bigendian, x) || !vineslam_core::readScalarField(msg->data.data(), msg->data.size(), n, msg->point_step, fy, msg->is_bigendian, y) ||
      !vineslam_core::readScalarField(msg->data.data(), msg->data.size(), n, msg->point_step, fz, msg->is_bigendian, z))
  {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Cannot read x/y/z from the point cloud (%zu points, point_step %u)", n, msg->point_step);
    return false;
  }

  // Points as received (invalid ones included: they keep the firing order for the azimuth estimate)
  std::vector<vineslam_core::Point> raw;
  raw.reserve(n);
  for (size_t i = 0; i < n; ++i)
  {
    raw.emplace_back(static_cast<float>(x[i]), static_cast<float>(y[i]), static_cast<float>(z[i]));
  }

  // Per-point times relative to the stamp
  const double stamp = rclcpp::Time(msg->header.stamp).seconds();
  std::vector<double> times;
  std::string time_source = "azimuth";
  vineslam_core::PointFieldInfo time_field;
  if (point_time_field_ != "azimuth" && vineslam_core::selectPointTimeField(fields, point_time_field_, time_field) && vineslam_core::readScalarField(msg->data.data(), msg->data.size(), n, msg->point_step, time_field, msg->is_bigendian, times))
  {
    static const std::map<std::string, vineslam_core::PointTimeUnit> units = { { "auto", vineslam_core::PointTimeUnit::AUTO },
                                                                               { "s", vineslam_core::PointTimeUnit::SECONDS },
                                                                               { "ms", vineslam_core::PointTimeUnit::MILLISECONDS },
                                                                               { "us", vineslam_core::PointTimeUnit::MICROSECONDS },
                                                                               { "ns", vineslam_core::PointTimeUnit::NANOSECONDS } };
    static const std::map<std::string, vineslam_core::PointTimeReference> references = { { "auto", vineslam_core::PointTimeReference::AUTO },
                                                                                         { "relative", vineslam_core::PointTimeReference::RELATIVE_TO_STAMP },
                                                                                         { "absolute", vineslam_core::PointTimeReference::ABSOLUTE } };
    const auto unit = units.count(point_time_unit_) ? units.at(point_time_unit_) : vineslam_core::PointTimeUnit::AUTO;
    const auto reference = references.count(point_time_reference_) ? references.at(point_time_reference_) : vineslam_core::PointTimeReference::AUTO;
    const auto used = vineslam_core::toSecondsRelativeToStamp(times, unit, reference, time_field.datatype, stamp);
    time_source = "field '" + time_field.name + "' (" + (used == vineslam_core::PointTimeReference::ABSOLUTE ? "absolute" : "relative") + ")";
  }
  else
  {
    if (point_time_field_ != "auto" && point_time_field_ != "azimuth")
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "Point time field '%s' not found in the cloud: estimating times from the azimuth", point_time_field_.c_str());
    }
    vineslam_core::estimatePointTimesFromAzimuth(raw, msg->height > 1 ? msg->width : n, scan_period_, rotation_clockwise_, stamp_at_scan_end_, times);
  }

  // Motion compensation with whatever motion source is available
  const vineslam_core::DeskewSource source = deskewer_.deskew(raw, times, stamp);
  const bool rotation_from_imu = last_imu_stamp_ >= 0.0 && std::abs(stamp - last_imu_stamp_) < 0.5;
  std::string motion;
  switch (source)
  {
    case vineslam_core::DeskewSource::ROTATION_AND_TRANSLATION:
      motion = std::string("rotation (") + (rotation_from_imu ? "imu" : "odom") + ") + translation (odom)";
      break;
    case vineslam_core::DeskewSource::ROTATION:
      motion = std::string("rotation (") + (rotation_from_imu ? "imu" : "odom") + ")";
      break;
    case vineslam_core::DeskewSource::TRANSLATION:
      motion = "translation (odom)";
      break;
    case vineslam_core::DeskewSource::NONE:
      motion = "none";
      break;
  }
  deskew_status_ = motion + ", times from " + time_source;
  if (deskew_status_ != last_deskew_report_)
  {
    RCLCPP_INFO(this->get_logger(), "Deskew: %s", deskew_status_.c_str());
    last_deskew_report_ = deskew_status_;
  }
  if (source == vineslam_core::DeskewSource::NONE)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "Deskew enabled but no recent IMU/odometry: scans are not motion-compensated");
  }

  points.clear();
  points.reserve(n);
  for (size_t i = 0; i < raw.size(); ++i)
  {
    const auto& p = raw[i];
    if (std::isfinite(p.x_) && std::isfinite(p.y_) && std::isfinite(p.z_))
    {
      points.push_back(p);
      if (rings)
      {
        rings->push_back(all_rings[i]);
      }
    }
  }
  return !points.empty();
}

void VineSLAMFeatureExtractor::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!has_imu_to_base_)
  {
    try
    {
      const auto tf = tf_buffer_->lookupTransform(core_params_.base_frame_id_, msg->header.frame_id, tf2::TimePointZero);
      tf2::Quaternion q;
      tf2::fromMsg(tf.transform.rotation, q);
      const tf2::Matrix3x3 m(q);
      for (int i = 0; i < 3; ++i)
      {
        for (int j = 0; j < 3; ++j)
        {
          imu_to_base_(i, j) = m[i][j];
        }
      }
      has_imu_to_base_ = true;
      RCLCPP_INFO(this->get_logger(), "Deskew: IMU mounting %s -> %s obtained from TF", msg->header.frame_id.c_str(), core_params_.base_frame_id_.c_str());
    }
    catch (const tf2::TransformException& e)
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "Deskew: IMU not used, no TF %s -> %s (%s)", msg->header.frame_id.c_str(), core_params_.base_frame_id_.c_str(), e.what());
      return;
    }
  }

  const double t = rclcpp::Time(msg->header.stamp).seconds();
  const Eigen::Vector3d gyro = imu_to_base_ * Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  const Eigen::Vector3d accel = imu_to_base_ * Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
  const bool stationary = has_odom_ && std::abs(last_odom_linear_vel_) < 0.01 && std::abs(last_odom_angular_vel_) < 0.01;
  gyro_bias_estimator_.update(t, gyro, accel, Eigen::Vector3d::Zero(), stationary);
  deskewer_.addAngularVelocity(t, gyro - gyro_bias_estimator_.gyroBias());
  last_imu_stamp_ = t;
}

void VineSLAMFeatureExtractor::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const double t = rclcpp::Time(msg->header.stamp).seconds();
  const auto& v = msg->twist.twist.linear;
  const auto& w = msg->twist.twist.angular;
  deskewer_.addLinearVelocity(t, Eigen::Vector3d(v.x, v.y, v.z));
  // Without a recent IMU, the odometry yaw rate is the rotation source
  if (last_imu_stamp_ < 0.0 || t - last_imu_stamp_ > 0.5)
  {
    deskewer_.addAngularVelocity(t, Eigen::Vector3d(w.x, w.y, w.z));
  }
  last_odom_linear_vel_ = v.x;
  last_odom_angular_vel_ = w.z;
  has_odom_ = true;
}

bool VineSLAMFeatureExtractor::getTransform(const std::string& source_frame, const std::string& target_frame, const rclcpp::Time& timestamp, geometry_msgs::msg::TransformStamped& transform)
{
  try
  {
    // Look up transform with timeout
    transform = tf_buffer_->lookupTransform(target_frame, source_frame, timestamp, rclcpp::Duration::from_seconds(config_.transform_timeout_));

    // Check transform age
    rclcpp::Time transform_time = transform.header.stamp;
    rclcpp::Duration age = timestamp - transform_time;

    if (age.seconds() > config_.max_transform_age_)
    {
      RCLCPP_WARN(this->get_logger(), "Transform from %s to %s is %.3f seconds old", source_frame.c_str(), target_frame.c_str(), age.seconds());
    }

    return true;
  }
  catch (const tf2::TransformException& e)
  {
    RCLCPP_WARN(this->get_logger(), "Could not get transform from %s to %s: %s", source_frame.c_str(), target_frame.c_str(), e.what());
    return false;
  }
}

void VineSLAMFeatureExtractor::initializeLidarToBaseTransform()
{
  const int max_retries = 10;
  const double retry_interval_seconds = 1.0;

  RCLCPP_INFO(this->get_logger(), "Attempting to get transform from %s to %s...", core_params_.lidar_frame_id_.c_str(), core_params_.base_frame_id_.c_str());

  for (int attempt = 1; attempt <= max_retries; ++attempt)
  {
    try
    {
      geometry_msgs::msg::TransformStamped transform_stamped = tf_buffer_->lookupTransform(core_params_.base_frame_id_, core_params_.lidar_frame_id_, rclcpp::Time(0), rclcpp::Duration::from_seconds(0.5));

      extractLidarToBaseTransform(transform_stamped);

      RCLCPP_INFO(this->get_logger(), "Successfully obtained transform %s -> %s", core_params_.lidar_frame_id_.c_str(), core_params_.base_frame_id_.c_str());
      RCLCPP_INFO(this->get_logger(), "Translation: [%.3f, %.3f, %.3f]", lidar_to_base_tf_.t_array_[0], lidar_to_base_tf_.t_array_[1], lidar_to_base_tf_.t_array_[2]);

      has_lidar_to_base_tf_ = true;
      return;
    }
    catch (const tf2::TransformException& e)
    {
      if (attempt < max_retries)
      {
        RCLCPP_WARN(this->get_logger(), "Transform lookup failed (attempt %d/%d): %s. Retrying in %.1f seconds...", attempt, max_retries, e.what(), retry_interval_seconds);

        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(retry_interval_seconds * 1000)));
      }
      else
      {
        RCLCPP_WARN(this->get_logger(), "Failed to get transform %s -> %s after %d attempts. Features will be in LiDAR frame.", core_params_.lidar_frame_id_.c_str(), core_params_.base_frame_id_.c_str(), max_retries);

        lidar_to_base_tf_ = vineslam_core::Tf::unitary();
        has_lidar_to_base_tf_ = false;
      }
    }
  }
}

void VineSLAMFeatureExtractor::extractLidarToBaseTransform(const geometry_msgs::msg::TransformStamped& transform_msg)
{
  // Extract translation
  std::array<float, 3> translation;
  translation[0] = static_cast<float>(transform_msg.transform.translation.x);
  translation[1] = static_cast<float>(transform_msg.transform.translation.y);
  translation[2] = static_cast<float>(transform_msg.transform.translation.z);

  // Extract rotation - convert quaternion directly to rotation matrix
  tf2::Quaternion quat;
  tf2::fromMsg(transform_msg.transform.rotation, quat);

  tf2::Matrix3x3 rot_matrix(quat);

  std::array<float, 9> rotation;
  rotation[0] = static_cast<float>(rot_matrix[0][0]);
  rotation[1] = static_cast<float>(rot_matrix[0][1]);
  rotation[2] = static_cast<float>(rot_matrix[0][2]);
  rotation[3] = static_cast<float>(rot_matrix[1][0]);
  rotation[4] = static_cast<float>(rot_matrix[1][1]);
  rotation[5] = static_cast<float>(rot_matrix[1][2]);
  rotation[6] = static_cast<float>(rot_matrix[2][0]);
  rotation[7] = static_cast<float>(rot_matrix[2][1]);
  rotation[8] = static_cast<float>(rot_matrix[2][2]);

  lidar_to_base_tf_ = vineslam_core::Tf(rotation, translation);
}

void VineSLAMFeatureExtractor::transformFeaturesToBaseLink(std::vector<vineslam_core::Corner>& corners, std::vector<vineslam_core::Planar>& planars, std::vector<vineslam_core::Planar>& planars_less_flat, vineslam_core::SemiPlane& ground_plane)
{
  // Transform corners
  for (auto& corner : corners)
  {
    corner.pos_ = corner.pos_ * lidar_to_base_tf_;
  }

  // Transform planars
  for (auto& planar : planars)
  {
    planar.pos_ = planar.pos_ * lidar_to_base_tf_;
  }

  // Transform planars
  for (auto& planar : planars_less_flat)
  {
    planar.pos_ = planar.pos_ * lidar_to_base_tf_;
  }

  // Transform ground plane points
  for (auto& pt : ground_plane.points_)
  {
    pt = pt * lidar_to_base_tf_;
  }

  for (auto& pt : ground_plane.extremas_)
  {
    pt = pt * lidar_to_base_tf_;
  }

  ground_plane.centroid_ = ground_plane.centroid_ * lidar_to_base_tf_;
}

void VineSLAMFeatureExtractor::cornersToPointCloud(const std::vector<vineslam_core::Corner>& corners, sensor_msgs::msg::PointCloud2& msg, const std::string& frame_id, const rclcpp::Time& timestamp)
{
  // Create point cloud message
  msg.header.frame_id = frame_id;
  msg.header.stamp = timestamp;
  msg.height = 1;
  msg.width = corners.size();
  msg.is_dense = true;
  msg.is_bigendian = false;

  // Define fields
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);

  if (corners.empty())
  {
    modifier.resize(0);
    return;
  }

  modifier.resize(corners.size());

  // Fill point data
  sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
  sensor_msgs::PointCloud2Iterator<float> iter_intensity(msg, "intensity");

  for (const auto& corner : corners)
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

void VineSLAMFeatureExtractor::planarsToPointCloud(const std::vector<vineslam_core::Planar>& planars, sensor_msgs::msg::PointCloud2& msg, const std::string& frame_id, const rclcpp::Time& timestamp)
{
  // Create point cloud message
  msg.header.frame_id = frame_id;
  msg.header.stamp = timestamp;
  msg.height = 1;
  msg.width = planars.size();
  msg.is_dense = true;
  msg.is_bigendian = false;

  // Define fields
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);

  if (planars.empty())
  {
    modifier.resize(0);
    return;
  }

  modifier.resize(planars.size());

  // Fill point data
  sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
  sensor_msgs::PointCloud2Iterator<float> iter_intensity(msg, "intensity");

  for (const auto& planar : planars)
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

void VineSLAMFeatureExtractor::groundPlaneToPointCloud(const vineslam_core::SemiPlane& ground_plane, sensor_msgs::msg::PointCloud2& msg, const std::string& frame_id, const rclcpp::Time& timestamp)
{
  // Create point cloud message
  msg.header.frame_id = frame_id;
  msg.header.stamp = timestamp;
  msg.height = 1;
  msg.width = ground_plane.points_.size();
  msg.is_dense = true;
  msg.is_bigendian = false;

  // Define fields
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32);

  if (ground_plane.points_.empty())
  {
    modifier.resize(0);
    return;
  }

  modifier.resize(ground_plane.points_.size());

  // Fill point data
  sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");

  for (const auto& point : ground_plane.points_)
  {
    *iter_x = point.x_;
    *iter_y = point.y_;
    *iter_z = point.z_;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }
}

void VineSLAMFeatureExtractor::logProcessingStats(double processing_time, size_t feature_count)
{
  processed_clouds_count_++;

  // Update moving averages
  double alpha = 1.0 / processed_clouds_count_;  // Simple average
  if (processed_clouds_count_ > 100)
  {
    alpha = 0.01;  // Exponential moving average for large counts
  }

  avg_processing_time_ = (1.0 - alpha) * avg_processing_time_ + alpha * processing_time;
  avg_feature_count_ = (1.0 - alpha) * avg_feature_count_ + alpha * feature_count;
}

}  // namespace vineslam_ros

// Main function for standalone node
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  try
  {
    auto node = std::make_shared<vineslam_ros::VineSLAMFeatureExtractor>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("vineslam_feature_extractor"), "Exception: %s", e.what());
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
