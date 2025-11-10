#include <vineslam_ros/vineslam_feature_extractor.h>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>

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
  lidar_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("lidar_points", config_.queue_size_, std::bind(&VineSLAMFeatureExtractor::pointCloudCallback, this, std::placeholders::_1));

  // Create publishers
  corners_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/corners", config_.queue_size_);
  planars_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/planars", config_.queue_size_);
  planars_less_flat_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/planars_less_flat", config_.queue_size_);
  ground_plane_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/features/ground_plane", config_.queue_size_);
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

  // Convert ROS2 PointCloud2 to internal format
  std::vector<vineslam_core::Point> points;
  if (!convertPointCloud(msg, points))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert point cloud");
    return;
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

  bool success = lidar_processor_->extractFeatures(points, corners, planars, planars_less_flat, ground_plane);

  if (!success)
  {
    RCLCPP_WARN(this->get_logger(), "Feature extraction failed");
    return;
  }

  // Transform features to base_link frame before publishing
  if (has_lidar_to_base_tf_)
  {
    transformFeaturesToBaseLink(corners, planars, planars_less_flat, ground_plane);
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
  json << "\"ground_points\": " << ground_plane.points_.size();
  json << "}";

  std_msgs::msg::String stats_msg;
  stats_msg.data = json.str();
  stats_publisher_->publish(stats_msg);
}

bool VineSLAMFeatureExtractor::convertPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Point>& points)
{
  try
  {
    // Create iterators for x, y, z fields
    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    points.clear();
    points.reserve(msg->width * msg->height);

    // Convert each point
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      // Check for finite values
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        points.emplace_back(*iter_x, *iter_y, *iter_z);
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
