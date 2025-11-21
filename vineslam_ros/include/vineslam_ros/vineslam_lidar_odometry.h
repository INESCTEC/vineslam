/**
 * @file vineslam_lidar_odometry_icp.h
 * @brief Header for ICP-based LiDAR odometry ROS2 node
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <vineslam_core/algorithms/odometry/icp.h>
#include <vineslam_core/data_structures/maps/occupancy_map.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/tf.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/params.h>

#include <memory>
#include <vector>
#include <string>
#include <deque>

namespace vineslam_ros
{

/**
 * @brief Configuration structure for ICP-based odometry
 */
struct ICPOdometryConfig
{
  // ICP parameters
  int max_icp_iterations_ = 100;        ///< Maximum iterations for ICP
  float icp_tolerance_ = 1e-3;          ///< Convergence tolerance
  float icp_distance_threshold_ = 0.5;  ///< Maximum correspondence distance
  bool reject_outliers_ = true;         ///< Enable outlier rejection

  // Feature selection
  bool use_corners_ = true;  ///< Use corner features
  bool use_planars_ = true;  ///< Use planar features

  // Occupancy map parameters
  float map_resolution_ = 0.2f;  ///< Grid resolution in meters
  float map_max_range_ = 50.0f;  ///< Maximum range for features

  // Motion model
  bool use_constant_velocity_ = false;  ///< Enable velocity prediction

  // External odometry integration
  bool use_external_odom_ = false;      ///< Use external odometry for initial guess
  bool use_imu_ = false;                ///< Use IMU gyroscope for initial guess
  float external_odom_timeout_ = 0.2f;  ///< Timeout for external odometry (seconds)
  float imu_timeout_ = 0.1f;            ///< Timeout for IMU data (seconds)

  // 2D mode
  bool enable_2d_mode_ = false;  ///< Constrain odometry to 2D (x, y, yaw only)

  // Differential drive constraints
  bool enable_differential_drive_ = false;  ///< Constrain to differential drive kinematics (no lateral motion)
};

/**
 * @brief ROS2 node for ICP-based LiDAR odometry
 *
 * This node receives corner and planar features from the feature extraction
 * node and performs scan-to-scan registration using ICP to estimate the
 * robot's motion.
 */
class VineSLAMLidarOdometryICP : public rclcpp::Node
{
public:
  /**
   * @brief Constructor
   * @param node_options ROS2 node options
   */
  explicit VineSLAMLidarOdometryICP(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());

  /**
   * @brief Destructor
   */
  ~VineSLAMLidarOdometryICP() = default;

private:
  // ============================================================================
  // Initialization
  // ============================================================================

  /**
   * @brief Load parameters from ROS2 parameter server
   */
  void loadParameters();

  /**
   * @brief Initialize core ICP components
   */
  void initializeCore();

  /**
   * @brief Initialize ROS2 publishers and subscribers
   */
  void initializeRosInterface();

  // ============================================================================
  // Callbacks
  // ============================================================================

  /**
   * @brief Callback for corner features
   * @param msg PointCloud2 message containing corner features
   */
  void cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Callback for planar features
   * @param msg PointCloud2 message containing planar features
   */
  void planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Callback for external odometry
   * @param msg Odometry message from external source
   */
  void externalOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief Callback for IMU data
   * @param msg IMU message
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /**
   * @brief Try to process odometry if features are available
   */
  void tryProcessOdometry();

  // ============================================================================
  // Processing
  // ============================================================================

  /**
   * @brief Main odometry processing function
   *
   * Runs ICP alignment between current and previous features,
   * updates pose estimate, and publishes results.
   */
  void processOdometry();

  /**
   * @brief Update target maps with current features
   *
   * Moves current features to previous and rebuilds occupancy maps
   * for next ICP iteration.
   */
  void updateTargetMaps();

  /**
   * @brief Compute initial guess from available sources
   * @return Initial transformation guess
   */
  vineslam_core::Tf computeInitialGuess();

  /**
   * @brief Integrate angular velocity from IMU
   * @param dt Time delta in seconds
   * @return Yaw angle change in radians
   */
  float integrateGyroscope(double dt);

  /**
   * @brief Apply 2D constraint to pose (zero out z, roll, pitch)
   * @param pose Pose to constrain
   */
  void apply2DConstraint(vineslam_core::Pose& pose);

  /**
   * @brief Apply differential drive constraint (zero lateral motion, constrain to forward/backward + rotation)
   * @param pose Pose to constrain
   * @param reference_pose Reference pose for computing motion direction
   */
  void applyDifferentialDriveConstraint(vineslam_core::Pose& pose, const vineslam_core::Pose& reference_pose);

  // ============================================================================
  // Publishing
  // ============================================================================

  /**
   * @brief Publish odometry message
   * @param pose Current accumulated pose
   * @param timestamp Message timestamp
   */
  void publishOdometry(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp);

  /**
   * @brief Publish pose stamped message
   * @param pose Current accumulated pose
   * @param timestamp Message timestamp
   */
  void publishPose(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp);

  /**
   * @brief Publish TF transform
   * @param pose Current accumulated pose
   * @param timestamp Message timestamp
   */
  void publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp);

  /**
   * @brief Publish statistics as JSON string
   */
  void publishStats();

  // ============================================================================
  // Utilities
  // ============================================================================

  /**
   * @brief Convert ROS PointCloud2 to Corner features
   * @param msg Input point cloud message
   * @param corners Output corner features
   * @return True if conversion successful
   */
  bool pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners);

  /**
   * @brief Convert ROS PointCloud2 to Planar features
   * @param msg Input point cloud message
   * @param planars Output planar features
   * @return True if conversion successful
   */
  bool pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars);

  /**
   * @brief Convert Pose to geometry_msgs Pose
   * @param pose Input pose
   * @return ROS geometry_msgs Pose
   */
  geometry_msgs::msg::Pose poseToGeometryMsg(const vineslam_core::Pose& pose);

  // ============================================================================
  // Member Variables
  // ============================================================================

  // Configuration
  ICPOdometryConfig config_;

  // ICP instances
  std::unique_ptr<vineslam_core::ICP<vineslam_core::Corner>> icp_corners_;
  std::unique_ptr<vineslam_core::ICP<vineslam_core::Planar>> icp_planars_;

  // Target maps (previous frame features)
  std::unique_ptr<vineslam_core::OccupancyMap> corner_map_;
  std::unique_ptr<vineslam_core::OccupancyMap> planar_map_;

  // Feature storage
  std::vector<vineslam_core::Corner> current_corners_;
  std::vector<vineslam_core::Planar> current_planars_;
  std::vector<vineslam_core::Corner> previous_corners_;
  std::vector<vineslam_core::Planar> previous_planars_;

  // State tracking
  vineslam_core::Pose accumulated_pose_;  ///< Accumulated odometry pose
  vineslam_core::Pose previous_pose_;     ///< Previous frame pose
  vineslam_core::Pose velocity_;          ///< Estimated velocity
  bool first_frame_ = true;               ///< First frame flag

  // External odometry integration
  nav_msgs::msg::Odometry::SharedPtr latest_external_odom_;
  rclcpp::Time latest_external_odom_time_;
  bool has_external_odom_ = false;

  // IMU integration
  std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_buffer_;
  rclcpp::Time latest_imu_time_;
  rclcpp::Time previous_imu_time_;
  bool has_imu_ = false;
  float integrated_yaw_ = 0.0f;

  // ROS interface
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr corners_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr planars_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr external_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Feature synchronization
  bool has_corners_ = false;
  bool has_planars_ = false;
  rclcpp::Time latest_corners_time_;
  rclcpp::Time latest_planars_time_;

  // Frame IDs
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string lidar_frame_id_;
  bool publish_tf_;

  // Statistics
  size_t total_frames_ = 0;
  size_t successful_frames_ = 0;
  double avg_rms_error_ = 0.0;
  double avg_processing_time_ms_ = 0.0;
};

}  // namespace vineslam_ros
