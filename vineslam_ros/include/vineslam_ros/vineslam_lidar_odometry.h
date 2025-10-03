/**
 * @file vineslam_lidar_odometry.h
 * @brief ROS2 node for LiDAR-based scan-to-scan odometry
 *
 * This node subscribes to corner and planar feature topics from the
 * feature extraction component and publishes odometry estimates using
 * the LeGO-LOAM algorithm.
 *
 * @author VineSLAM Development Team
 * @date 2025
 */

#ifndef VINESLAM_ROS_VINESLAM_LIDAR_ODOMETRY_H
#define VINESLAM_ROS_VINESLAM_LIDAR_ODOMETRY_H

#include <vineslam_core/algorithms/odometry/lidar_odometry.h>
#include <vineslam_core/data_structures/features/feature.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <memory>
#include <vector>
#include <string>

namespace vineslam_ros
{

/**
 * @struct VineSLAMOdometryConfig
 * @brief Configuration for the VineSLAM odometry ROS2 node
 */
struct VineSLAMOdometryConfig
{
  // Frame IDs
  std::string odom_frame_id_ = "odom";       ///< Odometry frame ID
  std::string base_frame_id_ = "base_link";  ///< Robot base frame ID
  std::string lidar_frame_id_ = "lidar";     ///< LiDAR sensor frame ID

  // ROS parameters
  size_t queue_size_ = 10;          ///< Subscriber/publisher queue size
  double max_publish_rate_ = 10.0;  ///< Maximum publishing rate (Hz)
  bool publish_tf_ = true;          ///< Whether to publish TF transforms
  bool publish_path_ = false;       ///< Whether to publish path
  bool publish_stats_ = true;       ///< Whether to publish statistics

  // Timing
  double transform_timeout_ = 0.1;       ///< Transform lookup timeout (seconds)
  double max_feature_time_diff_ = 0.05;  ///< Max time difference for feature sync (seconds)

  /**
   * @brief Default constructor
   */
  VineSLAMOdometryConfig() = default;
};

/**
 * @class VineSLAMLidarOdometry
 * @brief ROS2 node for LiDAR scan-to-scan odometry
 *
 * This node provides LiDAR-based odometry estimation using the LeGO-LOAM
 * algorithm. It subscribes to corner and planar feature topics and publishes
 * odometry estimates, TF transforms, and statistics.
 *
 * **Subscribed Topics:**
 * - `vineslam/features/corners` (sensor_msgs/PointCloud2): Corner features
 * - `vineslam/features/planars` (sensor_msgs/PointCloud2): Planar features
 *
 * **Published Topics:**
 * - `vineslam/lidar_odom` (nav_msgs/Odometry): Odometry estimate
 * - `vineslam/lidar_odom/pose` (geometry_msgs/PoseStamped): Pose estimate
 * - `vineslam/lidar_odom/stats` (std_msgs/String): Statistics (JSON format)
 *
 * **TF Transforms:**
 * - `base_link` → `odom`: Published if `publish_tf` is enabled
 *
 * @note Features must have `intensity` field populated with scan line index
 *       for proper correspondence matching.
 */
class VineSLAMLidarOdometry : public rclcpp::Node
{
public:
  /**
   * @brief Constructor with node options
   * @param node_options ROS2 node options
   */
  explicit VineSLAMLidarOdometry(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());

  /**
   * @brief Destructor
   */
  ~VineSLAMLidarOdometry() = default;

private:
  // ========================================================================
  // Initialization Methods
  // ========================================================================

  /**
   * @brief Load parameters from ROS parameter server
   */
  void loadParameters();

  /**
   * @brief Initialize core odometry algorithm
   */
  void initializeCore();

  /**
   * @brief Initialize ROS2 interface (subscribers, publishers)
   */
  void initializeRosInterface();

  // ========================================================================
  // Callback Methods
  // ========================================================================

  /**
   * @brief Callback for corner features
   * @param msg Corner features point cloud
   */
  void cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Callback for planar features
   * @param msg Planar features point cloud
   */
  void planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  // ========================================================================
  // Processing Methods
  // ========================================================================

  /**
   * @brief Process odometry when both feature types are available
   *
   * Computes odometry estimate and publishes results if features are
   * sufficiently synchronized.
   */
  void processOdometry();

  // ========================================================================
  // Publishing Methods
  // ========================================================================

  /**
   * @brief Publish odometry message
   * @param result Odometry result from core algorithm
   * @param timestamp Message timestamp
   */
  void publishOdometry(const vineslam_core::LidarOdometryResult& result, const rclcpp::Time& timestamp);

  /**
   * @brief Publish pose stamped message
   * @param result Odometry result from core algorithm
   * @param timestamp Message timestamp
   */
  void publishPose(const vineslam_core::LidarOdometryResult& result, const rclcpp::Time& timestamp);

  /**
   * @brief Publish TF transform
   * @param pose Pose to publish
   * @param timestamp Transform timestamp
   */
  void publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp);

  /**
   * @brief Publish statistics message
   */
  void publishStats();

  // ========================================================================
  // Utility Methods
  // ========================================================================

  /**
   * @brief Check if enough time has elapsed to publish
   * @return True if should publish, false otherwise
   */
  bool shouldPublish() const;

  /**
   * @brief Convert ROS PointCloud2 to corner features
   * @param msg Input point cloud message
   * @param corners Output corner features
   * @return True if conversion succeeded, false otherwise
   */
  bool pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners);

  /**
   * @brief Convert ROS PointCloud2 to planar features
   * @param msg Input point cloud message
   * @param planars Output planar features
   * @return True if conversion succeeded, false otherwise
   */
  bool pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars);

  /**
   * @brief Convert Pose to geometry_msgs Pose
   * @param pose Internal pose representation
   * @return ROS geometry_msgs Pose
   */
  geometry_msgs::msg::Pose poseToGeometryMsg(const vineslam_core::Pose& pose);

  /**
   * @brief Generate JSON statistics string
   * @return JSON-formatted statistics
   */
  std::string generateStatsJson() const;

  /**
   * @brief Update processing time statistics
   * @param processing_time Time in milliseconds
   */
  void updateProcessingStats(double processing_time);

  /**
   * @brief Log processing information periodically
   * @param result Latest odometry result
   */
  void logProcessingInfo(const vineslam_core::LidarOdometryResult& result);

  // ========================================================================
  // Member Variables
  // ========================================================================

  // Configuration
  VineSLAMOdometryConfig config_;                   ///< Node configuration
  vineslam_core::LidarOdometryConfig core_config_;  ///< Core algorithm config

  // Core algorithm
  std::unique_ptr<vineslam_core::LidarOdometry> lidar_odometry_;  ///< Odometry estimator

  // ROS2 interface
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr corners_sub_;  ///< Corner subscriber
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr planars_sub_;  ///< Planar subscriber

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;          ///< Odometry publisher
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;  ///< Pose publisher
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;           ///< Statistics publisher

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;  ///< TF broadcaster

  // Feature synchronization
  std::vector<vineslam_core::Corner> latest_corners_;  ///< Latest corner features
  std::vector<vineslam_core::Planar> latest_planars_;  ///< Latest planar features
  rclcpp::Time latest_corners_time_;                   ///< Timestamp of latest corners
  rclcpp::Time latest_planars_time_;                   ///< Timestamp of latest planars
  bool has_corners_ = false;                           ///< Whether corners are available
  bool has_planars_ = false;                           ///< Whether planars are available

  // Publishing control
  rclcpp::Time last_publish_time_;  ///< Last publication time

  // Statistics
  size_t processed_frames_ = 0;          ///< Total frames processed
  double avg_processing_time_ms_ = 0.0;  ///< Average processing time
};

}  // namespace vineslam_ros

#endif  // VINESLAM_ROS_VINESLAM_LIDAR_ODOMETRY_H
