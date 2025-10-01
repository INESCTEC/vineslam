#pragma once

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <vineslam_core/algorithms/odometry/lidar_odometry.h>

namespace vineslam_ros
{

/**
 * @brief ROS2 node for LiDAR odometry computation
 *
 * Subscribes to corner and planar features from vineslam_mapping and
 * computes frame-to-frame odometry using scan-to-scan matching.
 *
 * @note This provides geometric odometry that complements wheel odometry
 * and can be used as a measurement source in the particle filter.
 */
class VineSLAMLidarOdometry : public rclcpp::Node
{
public:
  /**
   * @brief Constructor
   * @param options Node options for composable node support
   */
  explicit VineSLAMLidarOdometry(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  // ============================================================================
  // Configuration
  // ============================================================================

  /**
   * @brief ROS-specific configuration
   */
  struct Config
  {
    std::string odom_frame_id_ = "odom_lidar";  ///< Odometry frame ID
    std::string base_frame_id_ = "base_link";   ///< Base frame ID
    std::string lidar_frame_id_ = "lidar";      ///< LiDAR sensor frame ID

    int queue_size_ = 10;             ///< Subscriber queue size
    bool publish_tf_ = true;          ///< Whether to publish TF
    double transform_timeout_ = 0.1;  ///< TF lookup timeout (seconds)

    double max_publish_rate_ = 20.0;  ///< Maximum publish rate (Hz)
  };
  Config config_;

  // Core LiDAR odometry configuration
  vineslam_core::LidarOdometryConfig core_config_;

  // ============================================================================
  // Core Processing
  // ============================================================================

  std::unique_ptr<vineslam_core::LidarOdometry> lidar_odometry_;

  // ============================================================================
  // ROS Interfaces
  // ============================================================================

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr corners_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr planars_sub_;

  // Publishers
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;

  // TF
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // ============================================================================
  // State
  // ============================================================================

  // Feature buffers
  std::vector<vineslam_core::Corner> latest_corners_;
  std::vector<vineslam_core::Planar> latest_planars_;
  bool has_corners_ = false;
  bool has_planars_ = false;

  rclcpp::Time latest_corners_time_;
  rclcpp::Time latest_planars_time_;

  // Timing
  rclcpp::Time last_publish_time_;

  // Statistics
  size_t processed_frames_ = 0;
  double avg_processing_time_ms_ = 0.0;

  // ============================================================================
  // Methods
  // ============================================================================

  /**
   * @brief Load ROS parameters
   */
  void loadParameters();

  /**
   * @brief Initialize core LiDAR odometry
   */
  void initializeCore();

  /**
   * @brief Initialize ROS interfaces (subscribers, publishers)
   */
  void initializeRosInterface();

  /**
   * @brief Corner features callback
   * @param msg Corner features point cloud
   */
  void cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Planar features callback
   * @param msg Planar features point cloud
   */
  void planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Process odometry computation when both features are available
   */
  void processOdometry();

  /**
   * @brief Convert pose from LiDAR coordinate frame to ROS REP-103 frame
   * @param lidar_pose Pose in LiDAR coordinates
   * @return Pose in ROS coordinates
   */
  vineslam_core::Pose lidarToRosCoordinates(const vineslam_core::Pose& lidar_pose);

  /**
   * @brief Publish odometry message
   * @param result Odometry computation result
   * @param timestamp Message timestamp
   */
  void publishOdometry(const vineslam_core::LidarOdometryResult& result, const rclcpp::Time& timestamp);

  /**
   * @brief Publish pose stamped message
   * @param result Odometry computation result
   * @param timestamp Message timestamp
   */
  void publishPose(const vineslam_core::LidarOdometryResult& result, const rclcpp::Time& timestamp);

  /**
   * @brief Publish TF transform
   * @param pose Current pose
   * @param timestamp Transform timestamp
   */
  void publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp);

  /**
   * @brief Publish statistics
   */
  void publishStats();

  /**
   * @brief Check if enough time has passed to publish
   * @return True if should publish
   */
  bool shouldPublish() const;

  /**
   * @brief Convert ROS PointCloud2 to Corner features
   * @param msg Point cloud message
   * @param corners Output corner features
   * @return True if conversion succeeded
   */
  bool pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners);

  /**
   * @brief Convert ROS PointCloud2 to Planar features
   * @param msg Point cloud message
   * @param planars Output planar features
   * @return True if conversion succeeded
   */
  bool pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars);

  /**
   * @brief Convert core Pose to ROS geometry_msgs Pose
   * @param pose Core pose
   * @return ROS pose message
   */
  geometry_msgs::msg::Pose poseToGeometryMsg(const vineslam_core::Pose& pose);

  /**
   * @brief Generate statistics JSON string
   * @return JSON formatted statistics
   */
  std::string generateStatsJson() const;

  /**
   * @brief Update processing statistics
   * @param processing_time Processing time in milliseconds
   */
  void updateProcessingStats(double processing_time);

  /**
   * @brief Log processing information
   * @param result Odometry result
   */
  void logProcessingInfo(const vineslam_core::LidarOdometryResult& result);
};

}  // namespace vineslam_ros
