/**
 * @file vineslam_feature_extractor.h
 * @brief ROS2 component for VineSLAM feature_extractor functionality
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <vineslam_core/algorithms/lidar_processing/lidar_processor.h>
#include <vineslam_core/algorithms/lidar_processing/ring_geometry.h>
#include <vineslam_core/algorithms/lidar_processing/deskewer.h>
#include <vineslam_core/algorithms/lidar_processing/point_time.h>
#include <vineslam_core/algorithms/localization/attitude_estimator.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/params.h>

#include <memory>
#include <string>
#include <vector>

namespace vineslam_ros
{

/**
 * @brief Configuration parameters for VineSLAM FeatureExtractor component
 */
struct FeatureExtractorConfig
{
  /// @brief Transform timeout for TF lookups (seconds)
  double transform_timeout_ = 1.0;

  /// @brief Maximum age of transform (seconds)
  double max_transform_age_ = 0.1;

  /// @brief Publishing queue size
  size_t queue_size_ = 10;
};

/**
 * @brief ROS2 component for VineSLAM FeatureExtractor operations
 *
 * This component handles LiDAR data processing for feature_extractor purposes.
 * It subscribes to point cloud data, extracts features using the VineSLAM
 * core algorithms, and publishes the results for visualization and further
 * processing. The component manages coordinate frame transformations and
 * provides a clean interface to the feature extracting pipeline.
 */
class VineSLAMFeatureExtractor : public rclcpp::Node
{
public:
  /**
   * @brief Constructor
   * @param node_options ROS2 node options
   */
  explicit VineSLAMFeatureExtractor(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());

  /**
   * @brief Destructor
   */
  ~VineSLAMFeatureExtractor() = default;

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
  bool convertPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Point>& points, std::vector<int>* rings = nullptr);

  /**
   * @brief Convert a point cloud and compensate the robot motion during the scan (lidar.deskew)
   *
   * Per-point times come from the cloud's time field (lidar.point_time_*) or, without one, from
   * the azimuth (spinning LiDARs). They are computed on the cloud as received, before invalid
   * points are dropped. The motion comes from whatever is available and recent: bias-corrected
   * gyro (imu/data), odometry yaw rate when there is no IMU, odometry linear velocity. With
   * nothing available the points are left as received and a throttled warning is logged.
   *
   * @param msg Point cloud in the LiDAR frame
   * @param points Output finite points, in the LiDAR frame at the cloud stamp
   * @return false if the cloud could not be read
   */
  bool convertAndDeskewPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Point>& points, std::vector<int>* rings = nullptr);

  /**
   * @brief Ring of every point of the cloud (same order as the cloud, invalid points included)
   * @return false if the configured ring source is not available in this cloud
   */
  bool readRings(const sensor_msgs::msg::PointCloud2& msg, std::vector<int>& rings);

  /** @brief IMU callback: bias-corrected angular velocity in base_link for the deskewer */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /** @brief Odometry callback: linear velocity (and yaw rate without IMU) for the deskewer */
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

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
  /// @brief FeatureExtractor configuration parameters
  FeatureExtractorConfig config_;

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

  bool lego_sets_ = false;                                                                    ///< features.lego_sets: also publish LeGO-LOAM's less-sharp edges and outliers
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr corners_less_sharp_publisher_;  ///< vineslam/features/corners_less_sharp
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr outliers_publisher_;            ///< vineslam/features/outliers
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr less_flat_lego_publisher_;      ///< vineslam/features/less_flat_lego

  /// @brief Statistics publisher (JSON format)
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_publisher_;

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

  // Deskewing (lidar.deskew)
  bool deskew_enabled_ = false;  ///< Compensate the robot motion during each scan
  // Ring of each point (lidar.ring_source): "elevation" (v2), "field", "organized" or "auto"
  std::string ring_source_param_ = "elevation";
  double ground_max_elevation_deg_ = -2.0;  ///< Rings below this elevation are ground candidates [deg]
  bool ring_source_resolved_ = false;
  vineslam_core::RingSource ring_source_ = vineslam_core::RingSource::ELEVATION;
  vineslam_core::RingCalibrator ring_calibrator_{ 5 };
  bool ring_geometry_set_ = false;
  bool organized_layout_known_ = false;
  vineslam_core::OrganizedLayout organized_layout_ = vineslam_core::OrganizedLayout::RING_SLOWEST;
  std::string point_time_field_ = "auto";                 ///< Per-point time field name, "auto", or "azimuth" (estimate)
  std::string point_time_unit_ = "auto";                  ///< "auto", "s", "ms", "us", "ns"
  std::string point_time_reference_ = "auto";             ///< "auto", "relative" (to the stamp), "absolute"
  double scan_period_ = 0.1;                              ///< Revolution period for the azimuth estimate [s]
  bool rotation_clockwise_ = true;                        ///< Spin direction seen from above for the azimuth estimate
  bool stamp_at_scan_end_ = true;                         ///< Whether the cloud stamp is the scan end (azimuth estimate)
  vineslam_core::Deskewer deskewer_;                      ///< Motion compensation
  vineslam_core::AttitudeEstimator gyro_bias_estimator_;  ///< Learns the gyro bias while stopped
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
  Eigen::Matrix3d imu_to_base_ = Eigen::Matrix3d::Identity();  ///< IMU frame -> base_link rotation (TF)
  bool has_imu_to_base_ = false;                               ///< Whether imu_to_base_ was obtained
  double last_imu_stamp_ = -1.0;                               ///< Stamp of the last IMU sample used [s]
  double last_odom_linear_vel_ = 0.0;                          ///< For the stationary detection (gyro bias)
  double last_odom_angular_vel_ = 0.0;                         ///< For the stationary detection (gyro bias)
  bool has_odom_ = false;                                      ///< Whether odometry was received
  std::string last_deskew_report_;                             ///< Last reported deskew sources (to log changes)
  std::string deskew_status_ = "disabled";                     ///< Deskew sources used for the last scan (stats)
};

}  // namespace vineslam_ros
