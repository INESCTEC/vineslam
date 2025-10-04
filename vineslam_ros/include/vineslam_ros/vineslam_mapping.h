/**
 * @file vineslam_mapping.h
 * @brief ROS2 component for VineSLAM mapping functionality
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <vineslam_core/algorithms/lidar_processing/lidar_processor.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/params.h>

#include <memory>
#include <string>
#include <vector>

namespace vineslam_ros
{

/**
 * @brief Configuration parameters for VineSLAM mapping component
 */
struct MappingConfig
{
  /// @brief World/global coordinate frame ID
  std::string world_frame_id_ = "map";

  /// @brief Robot base coordinate frame ID
  std::string base_frame_id_ = "base_link";

  /// @brief LiDAR sensor coordinate frame ID
  std::string lidar_frame_id_ = "lidar_frame";

  /// @brief LiDAR sensor type ("Velodyne", "Robosense", "Ouster")
  std::string lidar_type_ = "Velodyne";

  /// @brief Transform timeout for TF lookups (seconds)
  double transform_timeout_ = 1.0;

  /// @brief Maximum age of transform (seconds)
  double max_transform_age_ = 0.1;

  /// @brief Publishing queue size
  size_t queue_size_ = 10;
};

/**
 * @brief ROS2 component for VineSLAM mapping operations
 *
 * This component handles LiDAR data processing for mapping purposes.
 * It subscribes to point cloud data, extracts features using the VineSLAM
 * core algorithms, and publishes the results for visualization and further
 * processing. The component manages coordinate frame transformations and
 * provides a clean interface to the mapping pipeline.
 */
class VineSLAMMapping : public rclcpp::Node
{
public:
  /**
   * @brief Constructor
   * @param node_options ROS2 node options
   */
  explicit VineSLAMMapping(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());

  /**
   * @brief Destructor
   */
  ~VineSLAMMapping() = default;

private:
  /**
   * @brief Load ROS2 parameters
   */
  void loadParameters();

  /**
   * @brief Initialize TF2 listener and buffer
   */
  void initializeTransforms();

  /**
   * @brief Initialize ROS2 publishers and subscribers
   */
  void initializeRosInterface();

  /**
   * @brief Initialize core processing components
   */
  void initializeCore();

  /**
   * @brief Point cloud callback function
   * @param msg Incoming point cloud message
   */
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Convert ROS2 PointCloud2 to internal Point vector
   * @param msg ROS2 point cloud message
   * @param points Output vector of points
   * @return True if conversion successful
   */
  bool convertPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Point>& points);

  /**
   * @brief Transforms extracted features from LiDAR frame to base_link frame
   *
   * @param corners Corner features to transform (modified in-place)
   * @param planars Planar features to transform (modified in-place)
   * @param ground_plane Ground plane to transform (modified in-place)
   */
  void transformFeaturesToBaseLink(std::vector<vineslam_core::Corner>& corners, std::vector<vineslam_core::Planar>& planars, std::vector<vineslam_core::Planar>& planars_less_flat, vineslam_core::SemiPlane& ground_plane);

  /**
   * @brief Attempts to retrieve the LiDAR to base_link transform with retry logic
   */
  void initializeLidarToBaseTransform();

  /**
   * @brief Extracts and converts TF transform message to internal Tf representation
   */
  void extractLidarToBaseTransform(const geometry_msgs::msg::TransformStamped& transform_msg);

  /**
   * @brief Get transform from source to target frame
   * @param source_frame Source coordinate frame
   * @param target_frame Target coordinate frame
   * @param timestamp Time for transform lookup
   * @param transform Output transform
   * @return True if transform obtained successfully
   */
  bool getTransform(const std::string& source_frame, const std::string& target_frame, const rclcpp::Time& timestamp, geometry_msgs::msg::TransformStamped& transform);

  /**
   * @brief Convert corner features to ROS2 PointCloud2 message
   * @param corners Input corner features
   * @param msg Output point cloud message
   * @param frame_id Coordinate frame ID
   * @param timestamp Message timestamp
   */
  void cornersToPointCloud(const std::vector<vineslam_core::Corner>& corners, sensor_msgs::msg::PointCloud2& msg, const std::string& frame_id, const rclcpp::Time& timestamp);

  /**
   * @brief Convert planar features to ROS2 PointCloud2 message
   * @param planars Input planar features
   * @param msg Output point cloud message
   * @param frame_id Coordinate frame ID
   * @param timestamp Message timestamp
   */
  void planarsToPointCloud(const std::vector<vineslam_core::Planar>& planars, sensor_msgs::msg::PointCloud2& msg, const std::string& frame_id, const rclcpp::Time& timestamp);

  /**
   * @brief Convert ground plane points to ROS2 PointCloud2 message
   * @param ground_plane Input ground plane
   * @param msg Output point cloud message
   * @param frame_id Coordinate frame ID
   * @param timestamp Message timestamp
   */
  void groundPlaneToPointCloud(const vineslam_core::SemiPlane& ground_plane, sensor_msgs::msg::PointCloud2& msg, const std::string& frame_id, const rclcpp::Time& timestamp);

  /**
   * @brief Log processing statistics
   * @param processing_time Processing time in milliseconds
   * @param feature_count Number of extracted features
   */
  void logProcessingStats(double processing_time, size_t feature_count);

  // ROS2 Configuration
  /// @brief Mapping configuration parameters
  MappingConfig config_;

  /// @brief Core SLAM parameters
  vineslam_core::Parameters core_params_;

  // ROS2 Interface
  /// @brief Point cloud subscriber
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_subscriber_;

  /// @brief Corner features publisher
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr corners_publisher_;

  /// @brief Planar features publisher
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planars_publisher_;

  /// @brief Planar features less flat publisher
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planars_less_flat_publisher_;

  /// @brief Ground plane points publisher
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_plane_publisher_;

  // Transform Handling
  /// @brief TF2 buffer for transform management
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  /// @brief TF2 transform listener
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  /// @brief LiDAR->Base tf in vineslam_core format
  vineslam_core::Tf lidar_to_base_tf_;

  /// @brief Boolean to mark if the LiDAR->Base TF was successfully received
  bool has_lidar_to_base_tf_ = false;

  // Core Processing
  /// @brief LiDAR processing pipeline
  std::unique_ptr<vineslam_core::LidarProcessor> lidar_processor_;

  // Statistics
  /// @brief Count of processed point clouds
  size_t processed_clouds_count_ = 0;

  /// @brief Average processing time (milliseconds)
  double avg_processing_time_ = 0.0;

  /// @brief Average number of features extracted
  double avg_feature_count_ = 0.0;

  /// @brief Last message timestamp for logging
  rclcpp::Time last_message_time_;
};

}  // namespace vineslam_ros
