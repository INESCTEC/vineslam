/**
 * @file vineslam_localization.h
 * @brief Particle filter-based localization node for the VineSLAM system
 *
 * This header defines the VineSLAMLocalization ROS2 node which implements real-time
 * robot localization using a particle filter that fuses multiple sensor modalities:
 * - Wheel odometry for motion prediction
 * - GNSS position and heading for global constraints
 * - IMU attitude (roll/pitch) for orientation constraints
 * - LiDAR features (corners, planars, ground plane) for geometric constraints
 *
 * The node supports two initialization modes:
 * 1. Odometry-based: Initializes at the odometry origin [0,0]
 * 2. GNSS-based: Initializes at the first valid GNSS position
 *
 * @author VineSLAM Development Team
 * @date 2025
 */

#pragma once

// ROS2 Core
#include <rclcpp/rclcpp.hpp>

// ROS2 Messages
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <interactive_markers/menu_handler.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

// TF2
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>

// PCL
#include <pcl/point_types.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>

// VineSLAM Core
#include <vineslam_core/algorithms/localization/attitude_estimator.h>
#include <vineslam_core/algorithms/localization/particle_filter.h>
#include <vineslam_core/algorithms/localization/measurement_models/gnss_measurement_model.h>
#include <vineslam_core/algorithms/localization/measurement_models/imu_measurement_model.h>
#include <vineslam_core/algorithms/localization/measurement_models/lidar_measurement_model.h>
#include <vineslam_core/algorithms/localization/map_interface.h>
#include <vineslam_core/algorithms/localization/pose_refiner.h>
#include <vineslam_core/algorithms/localization/feature_scan_assembler.h>
#include <vineslam_core/algorithms/localization/motion_buffer.h>
#include <vineslam_core/algorithms/lidar_processing/voxel_filter.h>
#include <vineslam_core/algorithms/localization/scan_to_map_optimizer.h>
#include <vineslam_core/algorithms/mapping/icp.h>
#include <vineslam_core/algorithms/mapping/keyframe_cloud_store.h>
#include <vineslam_core/algorithms/mapping/keyframe_local_map.h>
#include <vineslam_core/algorithms/mapping/feature_mapper.h>
#include <vineslam_core/algorithms/mapping/keyframes.h>
#include <vineslam_core/backend/pose_graph.h>  // no GTSAM types; PoseGraph itself is only linked with VINESLAM_WITH_GTSAM
#include <vineslam_core/serialization/topological_map_writer.h>
#include <vineslam_core/serialization/topological_map_parser.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/utils/geodetic.h>
#include <vineslam_core/params.h>

// Standard Library
#include <future>
#include <deque>
#include <memory>
#include <string>
#include <chrono>
#include <thread>
#include <experimental/filesystem>

namespace vineslam_ros
{

/**
 * @brief Configuration parameters for VineSLAM Localization Node
 *
 * This struct contains all configurable parameters for the localization node,
 * organized into logical groups for easy management and parameter loading.
 */
struct VineSLAMLocalizationConfig
{
  // ROS Communication Settings
  int queue_size_ = 10;             ///< Subscriber/publisher queue size
  double transform_timeout_ = 0.1;  ///< TF lookup timeout (seconds)
  double max_transform_age_ = 1.0;  ///< Maximum acceptable transform age (seconds)

  // SLAM Settings
  bool enable_mapping_;  ///> Boolean - SLAM or Localization-only

  // Publishing Settings
  bool publish_particles_ = true;   ///< Whether to publish particle cloud for visualization
  bool publish_tf_ = true;          ///< Whether to publish map->base_link transform
  bool publish_stats_ = true;       ///< Whether to publish filter statistics
  double max_publish_rate_ = 10.0;  ///< Maximum publishing rate (Hz)

  double max_pose_uncertainty_xyz_ = 0.5;                  ///< Maximum uncertainty value for estimated position
  double max_pose_uncertainty_yaw_ = 20.0 * M_PI / 180.0;  ///< Maximum uncertainty value for estimated orientation
};

/**
 * @brief Particle filter-based localization node
 *
 * VineSLAMLocalization implements a robust multi-sensor fusion localization system
 * using a particle filter framework. The node processes sensor data asynchronously
 * and performs fusion updates when sufficient motion has occurred.
 *
 * ## Coordinate Frame Convention
 * - **Map Frame**: Global reference frame, either at odometry origin or first GNSS position
 * - **Base Frame**: Robot base_link frame
 * - **Sensor Frames**: Individual sensor frames (IMU, GPS, LiDAR)
 *
 * ## Initialization Sequence
 * 1. Load parameters and create sensor models
 * 2. Wait for first odometry message to establish origin
 * 3. If GNSS enabled: wait for first valid GNSS+heading to initialize position
 * 4. If GNSS disabled: initialize at odometry origin [0,0,0]
 * 5. Begin localization updates
 *
 * ## Update Cycle
 * 1. **Prediction**: Apply odometry-based motion model to all particles
 * 2. **Measurement**: Evaluate particle weights using available sensor models
 * 3. **Resampling**: Resample particles based on weights (adaptive)
 * 4. **Estimation**: Compute weighted mean pose and uncertainty
 * 5. **Publishing**: Publish pose estimate, particles, path, and statistics
 *
 * ## Sensor Integration
 * - **Odometry**: Primary motion model (required)
 * - **GNSS**: Global position constraint (optional, configurable)
 * - **IMU**: Roll/pitch attitude constraint (optional, configurable)
 * - **LiDAR**: Geometric feature constraints (future work)
 *
 * @note Currently implements GNSS+IMU fusion. LiDAR feature matching is planned.
 */
class VineSLAMLocalization : public rclcpp::Node
{
public:
  /**
   * @brief Construct a new VineSLAMLocalization node
   *
   * Initializes the localization node by loading parameters, setting up ROS
   * communication, and preparing core localization components. The particle
   * filter itself is initialized later when sufficient sensor data is available.
   *
   * @param node_options ROS2 node options for configuration
   */
  explicit VineSLAMLocalization(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());

  /**
   * @brief Destruct a new VineSLAMLocalization node
   *
   * Saves the map files if mapping is enabled
   */
  ~VineSLAMLocalization();

private:
  // ============================================================================
  // CONFIGURATION
  // ============================================================================

  VineSLAMLocalizationConfig config_;                        ///< Node configuration parameters
  vineslam_core::ParticleFilterConfig pf_config_;            ///< Particle filter configuration
  vineslam_core::GNSSMeasurementConfig gnss_config_;         ///< GNSS measurement model configuration
  vineslam_core::IMUMeasurementConfig imu_config_;           ///< IMU measurement model configuration
  vineslam_core::LiDARMeasurementModelConfig lidar_config_;  ///< LiDAR measurement model configuration
  vineslam_core::FeatureMapperConfig mapper_config_;         ///< Feature Mapper configuration

  // ============================================================================
  // CORE COMPONENTS
  // ============================================================================

  std::unique_ptr<vineslam_core::ParticleFilter> particle_filter_;     ///< Main particle filter instance
  std::shared_ptr<vineslam_core::GNSSMeasurementModel> gnss_model_;    ///< GNSS measurement model
  std::shared_ptr<vineslam_core::IMUMeasurementModel> imu_model_;      ///< IMU measurement model
  std::shared_ptr<vineslam_core::LiDARMeasurementModel> lidar_model_;  ///< LiDAR measurement model

  /** @brief refinement.mode: Gauss-Newton refinement of the estimate (Fase 1, F1.5) */
  enum class RefinementMode
  {
    OFF,          ///< Not run (v2)
    DIAGNOSTICS,  ///< Run after every LiDAR update and reported in the stats; the estimate is unchanged
  };
  RefinementMode refinement_mode_ = RefinementMode::OFF;
  vineslam_core::PoseRefinerConfig refiner_config_;           ///< refinement.* parameters (noise and kernel from lidar.point_to_plane.*)
  std::unique_ptr<vineslam_core::PoseRefiner> pose_refiner_;  ///< Created when refinement_mode_ is not OFF
  vineslam_core::RefineResult last_refinement_;               ///< Result of the last refinement
  float last_refinement_cluster_mass_ = 0.0f;                 ///< Weight fraction of the dominant cluster it started from
  size_t refinement_count_ = 0;                               ///< Refinements run
  size_t refinement_outcomes_[5] = {};                        ///< Per vineslam_core::RefineOutcome

  /** @brief scan_to_map.mode: LeGO-LOAM scan-to-map optimisation against the latest keyframes (v3 S1) */
  enum class ScanToMapMode
  {
    OFF,          ///< Not run (v2)
    DIAGNOSTICS,  ///< Run after every LiDAR update from the dominant particle cluster, reported; the estimate is unchanged
    APPLY,        ///< As DIAGNOSTICS, and the particles are moved rigidly to the optimised pose (v3 S3)
  };
  double scan_to_map_gain_ = 1.0;                     ///< scan_to_map.gain: fraction of the correction applied (1 = LeGO-LOAM)
  double scan_to_map_max_correction_xy_ = 0.5;        ///< Larger corrections are rejected [m]
  double scan_to_map_max_correction_angle_ = 0.0524;  ///< Larger roll / pitch / yaw corrections are rejected [rad]
  size_t scan_to_map_applied_ = 0, scan_to_map_rejected_ = 0;
  bool scan_to_map_publish_map_ = false;                                                      ///< scan_to_map.publish_map: global map of the keyframe clouds on /vineslam/scan_to_map/map
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_to_map_map_publisher_;     ///< /vineslam/scan_to_map/map (local map)
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_to_map_global_publisher_;  ///< /vineslam/scan_to_map/map_global (whole map at the current keyframe poses)
  double scan_to_map_last_global_publish_ = -1.0;                                             ///< [s]
  float scan_to_map_global_ms_ = 0.0f;                                                        ///< Time of the last global map rebuild
  double scan_to_map_last_map_publish_ = -1.0;                                                ///< [s]
  /** @brief scan_to_map.local_map: which keyframes make the optimiser's local map (v3 S5) */
  enum class LocalMapSelection
  {
    RECENT,  ///< The latest scan_to_map.keyframes (LeGO-LOAM with loop closure)
    RADIUS,  ///< Within scan_to_map.local_radius, one per scan_to_map.keyframe_voxel (LeGO-LOAM without loop closure)
  };
  LocalMapSelection scan_to_map_local_map_ = LocalMapSelection::RECENT;
  double scan_to_map_local_radius_ = 40.0;                              ///< [m] (inside the 50 m of the resident topological nodes)
  double scan_to_map_keyframe_voxel_ = 1.0;                             ///< [m]
  std::vector<size_t> scan_to_map_local_ids_;                           ///< Keyframes of the last local map build
  std::unique_ptr<vineslam_core::KeyframeCloudStore> keyframe_clouds_;  ///< Keyframe scans per topological node, released with the nodes

  // Loop closures (v3 S7): LeGO-LOAM's detection and ICP registration, plus a degeneracy test
  bool loop_enabled_ = false;                ///< loop.enabled (needs mapping.backend shadow / pose_graph and scan_to_map)
  double loop_search_radius_ = 7.0;          ///< loop.search_radius: candidate keyframes within this distance [m]
  double loop_min_time_gap_ = 30.0;          ///< loop.min_time_gap: and at least this older [s]
  int loop_history_keyframes_ = 25;          ///< loop.history_keyframes: submap = candidate +- this many keyframes
  double loop_max_fitness_ = 0.3;            ///< loop.max_fitness: ICP fitness score acceptance [m^2] (LeGO-LOAM)
  bool loop_reject_degenerate_ = false;      ///< loop.reject_degenerate: reject registrations degenerate in some direction (rows); off = LeGO-LOAM
  bool loop_refine_ = false;                 ///< loop.refine: refine the ICP result with the scan-to-map optimiser; off = LeGO-LOAM
  double loop_max_correction_base_ = 0.5;    ///< loop.max_correction_base: plausible correction of the newest keyframe [m] ...
  double loop_max_correction_ratio_ = 0.02;  ///< loop.max_correction_ratio: ... plus this fraction of the path since the candidate (0 = no test, LeGO-LOAM)
  size_t loop_rejected_implausible_ = 0;
  double loop_sigma_rotation_ = 0.0;     ///< loop.sigma_rotation [rad]; 0 = sqrt(fitness) (LeGO-LOAM)
  double loop_sigma_translation_ = 0.0;  ///< loop.sigma_translation [m]; 0 = sqrt(fitness) (LeGO-LOAM)
  double loop_min_interval_ = 1.0;       ///< loop.min_interval: between attempts [s]
  double loop_last_attempt_ = -1.0;
  size_t loop_attempts_ = 0, loop_accepted_ = 0, loop_rejected_fitness_ = 0, loop_rejected_degenerate_ = 0, loop_failed_ = 0;
  double loop_last_correction_ = 0.0;  ///< Translation of the last accepted loop's correction of the newest keyframe [m]
  float loop_last_fitness_ = 0.0f;
  std::deque<std::pair<size_t, size_t>> loop_rejected_pairs_;  ///< Latest rejected attempts (for RViz)
  bool rebuild_on_export_ = false;
  bool rebuild_after_loop_ = false;      ///< mapping.rebuild_after_loop
  float last_active_rebuild_ms_ = 0.0f;  ///< mapping.rebuild_on_export: rebuild the topological map from the keyframes at their final poses
  bool backend_use_gnss_ = true;         ///< mapping.backend.use_gnss: GNSS factors in the pose graph

  /** @brief Tries a loop closure between the newest keyframe and an old one nearby; adds the factor if accepted */
  bool tryLoopClosure(const rclcpp::Time& timestamp);
  ScanToMapMode scan_to_map_mode_ = ScanToMapMode::OFF;
  /** @brief scan_to_map.features: which scan features the optimisation and its keyframes use */
  enum class ScanToMapFeatures
  {
    VINESLAM,  ///< corners, planars + ground of the filter
    LEGO,      ///< LeGO-LOAM's: less-sharp edges, less flat + outliers (features.lego_sets in the extractor)
  };
  ScanToMapFeatures scan_to_map_features_ = ScanToMapFeatures::VINESLAM;
  std::vector<vineslam_core::Corner> latest_less_sharp_;  ///< LeGO-LOAM sets of the latest scan
  std::vector<vineslam_core::Planar> latest_lego_less_flat_;
  std::vector<vineslam_core::Point> latest_outliers_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr less_sharp_subscriber_;      ///< vineslam/features/corners_less_sharp
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr outliers_subscriber_;        ///< vineslam/features/outliers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr less_flat_lego_subscriber_;  ///< vineslam/features/less_flat_lego
  vineslam_core::ScanToMapConfig scan_to_map_config_;                                         ///< scan_to_map.* (LeGO-LOAM values)
  vineslam_core::KeyframeLocalMapConfig scan_to_map_map_config_;                              ///< scan_to_map.keyframes, voxel sizes
  std::unique_ptr<vineslam_core::ScanToMapOptimizer> scan_to_map_;                            ///< Created when the mode is not OFF
  std::unique_ptr<vineslam_core::KeyframeLocalMap> scan_to_map_map_;                          ///< Corner and surface clouds of the latest keyframes
  bool scan_to_map_map_dirty_ = false;                                                        ///< A keyframe was added since the last build
  vineslam_core::ScanToMapResult last_scan_to_map_;                                           ///< Last optimisation
  vineslam_core::Pose last_scan_to_map_correction_;                                           ///< Its optimised pose minus the start (map frame position, angles)
  size_t scan_to_map_count_ = 0;                                                              ///< Optimisations run
  size_t scan_to_map_degenerate_ = 0;                                                         ///< ... with degenerate directions
  size_t scan_to_map_no_map_ = 0;                                                             ///< LiDAR updates without a local map yet
  double scan_to_map_sum_dyaw_ = 0.0, scan_to_map_sum_dz_ = 0.0;                              ///< Sums of the corrections (systematic bias)
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr scan_to_map_pose_publisher_;  ///< /vineslam/scan_to_map/pose

  /** @brief ground.observation: z/roll/pitch observed from the ground planes after each LiDAR update (G1) */
  enum class GroundObservation
  {
    OFF,           ///< Not run (v2)
    Z,             ///< Shift the particles' z (roll/pitch from the IMU; the ground roll/pitch only reported)
    Z_ROLL_PITCH,  ///< Shift z, roll and pitch (without an IMU attitude)
  };
  GroundObservation ground_observation_ = GroundObservation::OFF;
  vineslam_core::PoseRefinerConfig ground_config_;                ///< ground.* parameters: z/roll/pitch against the ground planes only
  float ground_gain_ = 0.3f;                                      ///< Fraction of the observed correction applied per update
  std::unique_ptr<vineslam_core::PoseRefiner> ground_estimator_;  ///< Created when ground_observation_ is not OFF
  vineslam_core::RefineResult last_ground_;                       ///< Last ground observation
  size_t ground_count_ = 0;                                       ///< Ground observations run
  size_t ground_outcomes_[5] = {};                                ///< Per vineslam_core::RefineOutcome

  // Keyframes (Fase 2 F2.1): mapping.keyframes.* / mapping.map_from_keyframes
  bool keyframes_enabled_ = false;                         ///< Create and store keyframes (no effect on the map by itself)
  bool map_from_keyframes_ = false;                        ///< Only keyframe scans are inserted into the map
  vineslam_core::KeyframeSelectorConfig keyframe_config_;  ///< Creation thresholds
  std::unique_ptr<vineslam_core::KeyframeSelector> keyframe_selector_;
  vineslam_core::KeyframeStore keyframes_;                                           ///< Keyframes of the session
  std::unique_ptr<vineslam_core::PoseRefiner> keyframe_clusters_;                    ///< Only its dominantClusterPose() (unimodality test)
  size_t keyframes_postponed_ = 0;                                                   ///< Updates where a keyframe was due but the PF was multimodal
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr keyframes_publisher_;  ///< /vineslam/keyframes

  /**
   * @brief Creates a keyframe from the current scan if the selector says so (or always when force)
   * @return true if a keyframe was created
   */
  bool maybeCreateKeyframe(const rclcpp::Time& timestamp, bool force);
  /** @brief Scan-to-map optimisation of the current scan from the dominant particle cluster (scan_to_map.mode) */
  void runScanToMap(const rclcpp::Time& timestamp);
  /** @brief Publishes the global map of the keyframe clouds (scan_to_map.publish_map) */
  void publishScanToMapMap(const rclcpp::Time& timestamp);
  /** @brief Releases (write to file, free) the keyframe scans of nodes far from the robot and reloads the near ones */
  void manageKeyframeResidency(const vineslam_core::Pose& robot_pose);
  /**
   * @brief Publishes the whole map of the keyframe clouds at their current poses (after loop
   *        closures and every 30 keyframes), node by node: the nodes on file are read and dropped
   *        one at a time, so only the published message holds the whole map
   */
  void publishGlobalMap(const rclcpp::Time& timestamp);
  /** @brief Writes the resident keyframe scans and the LeGO-LOAM-like map of every keyframe at its final pose (PLY) */
  /**
   * @brief Rebuilds the topological map from the keyframes at their final (pose graph) poses (v3 S7b)
   *
   * The node contents written during the run are discarded and the filter features of every
   * keyframe are inserted again in id order, allocating and releasing nodes (written to file) as
   * the run does, so that memory stays bounded. Used at shutdown when loop closures or the pose
   * graph moved the keyframes (mapping.rebuild_on_export).
   */
  void rebuildTopologicalMapFromKeyframes();
  /**
   * @brief After a loop closure: the loaded topological nodes are cleared and the resident keyframes'
   *        filter features inserted again at their corrected poses (mapping.rebuild_after_loop); the
   *        nodes on file keep their content until rebuildTopologicalMapFromKeyframes()
   */
  void rebuildActiveTopologicalNodes();
  void exportKeyframeMap();
  /** @brief Publishes a cloud (x, y, z, map frame) */
  void publishCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher, const std::vector<Eigen::Vector3f>& points, const rclcpp::Time& timestamp);
  /** @brief Scan features as the optimiser uses them: corners (voxel corner leaf), planars + ground (voxel surface leaf) */
  void scanToMapClouds(std::vector<Eigen::Vector3f>& corners, std::vector<Eigen::Vector3f>& surfaces, std::vector<Eigen::Vector3f>& outliers) const;

  // Pose graph back-end (Fase 2 F2.2): mapping.backend ("none" | "shadow")
  // GNSS use (gnss.use_in_filter, gnss.init_heading_from_track)
  bool gnss_use_in_filter_ = true;         ///< GNSS measurement model in the particle weights (false: only initialisation and the graph)
  bool gnss_init_from_track_ = false;      ///< Initial yaw from the GNSS track instead of the heading topic
  double gnss_init_track_distance_ = 3.0;  ///< Straight distance used for the track heading [m]
  bool track_ref_set_ = false;             ///< First fix of the current straight stretch stored
  Eigen::Vector3d track_ref_enu_ = Eigen::Vector3d::Zero();
  vineslam_core::Pose track_ref_odom_;          ///< Odometry pose at that fix
  std::vector<Eigen::Vector2d> track_fixes_;    ///< Fixes of the current stretch (straightness check)
  double gnss_init_track_max_deviation_ = 0.1;  ///< Maximum distance of the stretch's fixes to its chord [m]

  bool backend_shadow_ = false;                 ///< Keyframe graph optimised and published; nothing fed back to the PF or the map
  bool backend_feedback_ = false;               ///< mapping.backend "pose_graph": the graph correction re-anchors the particles at every keyframe
  double backend_max_correction_xy_ = 0.2;      ///< Larger corrections are applied over several keyframes [m]
  double backend_max_correction_yaw_ = 0.0175;  ///< [rad]
  size_t backend_corrections_ = 0;              ///< Re-anchorings applied
  size_t backend_corrections_limited_ = 0;      ///< Of which capped by the maximum
  double backend_last_correction_xy_ = 0.0, backend_last_correction_yaw_ = 0.0;
  struct GnssFix
  {
    double stamp_ = -1.0;                                 ///< [s]
    Eigen::Vector3d position_ = Eigen::Vector3d::Zero();  ///< Map frame (ENU from the datum) [m]
    double sigma_xy_ = 0.0;                               ///< From the message covariance, or the parameter
    int status_ = -1;
  } last_gnss_fix_;
  double backend_gnss_sigma_xy_ = 0.05;                                                         ///< When the fix has no covariance [m]
  double backend_gnss_sigma_z_ = 0.1;                                                           ///< Vertical sigma [m] (large when the receiver gives no altitude)
  double backend_gnss_sigma_xy_min_ = 0.0;                                                      ///< Floor of the horizontal sigma of the GNSS factors (consecutive fixes have correlated errors) [m]
  int backend_gnss_min_status_ = 0;                                                             ///< Minimum NavSatStatus.status for a GNSS factor
  double backend_gnss_max_age_ = 0.15;                                                          ///< Maximum time between the fix and the keyframe [s]
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_markers_publisher_;  ///< /vineslam/graph/markers
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr graph_path_publisher_;                      ///< /vineslam/graph/path (optimised keyframes)
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr graph_pf_path_publisher_;                   ///< /vineslam/graph/pf_path (PF keyframe poses)
#ifdef VINESLAM_WITH_GTSAM
  std::unique_ptr<vineslam_core::PoseGraph> pose_graph_;
#endif

  /** @brief Adds the keyframe just created to the graph (attitude and GNSS factors), optimises, publishes */
  void addKeyframeToGraph(const rclcpp::Time& timestamp);

  /** @brief Graph markers and paths for RViz */
  void publishGraph(const rclcpp::Time& timestamp);
  std::unique_ptr<vineslam_core::Geodetic> geodetic_converter_;  ///< Geodetic coordinate converter

  // ============================================================================
  // MAPPING COMPONENTS
  // ============================================================================

  std::unique_ptr<vineslam_core::TopologicalMap> map_;                          ///< Topological map (can be pre-loaded or built online)
  std::unique_ptr<vineslam_core::LocalizationMappingInterface> map_interface_;  ///< Interface structure to transform topolgoical map in a lookup table
  std::unique_ptr<vineslam_core::FeatureMapper> feature_mapper_;                ///< Feature Mapping handler for global map registration

  // ============================================================================
  // ROS INFRASTRUCTURE
  // ============================================================================

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;                     ///< TF2 transform buffer
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;        ///< TF2 transform listener
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;  ///< TF2 transform broadcaster
  nav_msgs::msg::Path path_msg_;                                   ///< Accumulated path for visualization

  // ============================================================================
  // SUBSCRIBERS
  // ============================================================================

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr corners_subscriber_;            ///< Corner features subscriber
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr planars_subscriber_;            ///< Planar features subscriber
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr planars_less_flat_subscriber_;  ///< Less flat planar features subscriber
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ground_plane_subscriber_;       ///< Ground plane subscriber
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;                        ///< IMU data subscriber
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_subscriber_;                  ///< GPS position subscriber
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr gps_heading_subscriber_;   ///< GPS heading subscriber
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;                     ///< Odometry subscriber

  // ============================================================================
  // PUBLISHERS
  // ============================================================================

  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_publisher_;    ///< Estimated pose publisher
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_publisher_;               ///< Particle cloud publisher
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;                              ///< Accumulated path publisher
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr gps_publisher_;                   ///< GPS input visualization publisher
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;                          ///< Odometry input visualization publisher
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_publisher_;                           ///< Statistics publisher (JSON format)
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mapping_stats_publisher_;                   ///< Mapping statistics publisher (JSON format)
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr corners_map_publisher_;             ///< Pointcloud global map of corner features publisher
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr planars_map_publisher_;             ///< Pointcloud global map of planar features publisher
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_map_publisher_;              ///< Pointcloud global map of ground features publisher
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr topological_map_publisher_;  ///< Topological map visualization publisher
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr vineslam_state_publisher_;                  ///< Localization state publisher based on particles uncertainty - VINESLAM_OK, VINESLAM_ERROR
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr correspondences_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr attitude_publisher_;  ///< IMU attitude (x = roll, y = pitch) in base frame [rad]

  // ============================================================================
  // INTERACTIVE MARKERS
  // ============================================================================

  interactive_markers::MenuHandler im_menu_handler_;                         ///< Interactive Marker menu for localization localization
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> im_server_;  ///< Interactive Marker server for localization localization

  // ============================================================================
  // TIMERS
  // ============================================================================

  rclcpp::TimerBase::SharedPtr map_publish_timer_;    ///> ROS Timer to publish the global maps
  rclcpp::TimerBase::SharedPtr mapping_stats_timer_;  ///> ROS Timer to publish the global maps' statistics

  // ============================================================================
  // STATE MANAGEMENT
  // ============================================================================

  bool initialized_ = false;                ///< Whether particle filter has been initialized
  bool init_odom_ = true;                   ///< Whether waiting for first odometry message
  bool map_is_empty_ = true;                ///< Whether waiting for first lidar message to initialize the map
  bool has_new_imu_data_ = false;           ///< Flag indicating new IMU data available
  bool has_new_gnss_data_ = false;          ///< Flag indicating new GNSS data available
  bool has_new_gnss_heading_data_ = false;  ///< Flag indicating new GNSS heading available
  bool has_new_lidar_features_ = false;     ///< Flag indicating new LiDAR features available
  bool has_gnss_origin_ = false;            ///< Whether GNSS origin has been established
  bool has_lidar_features_ = false;         ///< Whether LiDAR features are available

  double heading_data_ = 0.0;             ///< Latest GNSS heading (radians)
  double initial_heading_offset_ = -1.0;  ///< Initial heading offset for calibration

  vineslam_core::Pose last_odom_pose_;  ///< Last odometry pose (in map frame)
  vineslam_core::Pose init_odom_pose_;  ///< Initial odometry pose (establishes odometry origin)
  vineslam_core::Pose init_gnss_pose_;  ///< Initial GNSS pose (establishes map origin if GNSS-based)

  rclcpp::Time last_update_time_;   ///< Timestamp of last filter update
  rclcpp::Time last_publish_time_;  ///< Timestamp of last pose publication

  float accumulated_gyro_roll_ = 0.0f;   ///> Accumulated roll from gyro integration between PF predicts [rad]
  float accumulated_gyro_pitch_ = 0.0f;  ///> Accumulated pitch from gyro integration between PF predicts [rad]
  float accumulated_gyro_yaw_ = 0.0f;    ///> Accumulated yaw from gyro integration between PF predicts [rad]
  rclcpp::Time last_predict_time_;       ///> Timestamp of last particle filter predict step
  rclcpp::Time last_imu_time_;           ///> Timestamp of last IMU message for dt calculation
  float first_imu_roll_ = 0.0f;          ///> Previous angular velocity (X) for integration [rad/s]
  float first_imu_pitch_ = 0.0f;         ///> Previous angular velocity (Z) for integration [rad/s]
  bool has_last_imu_ = false;            ///> Flag indicating first IMU message received

  vineslam_core::AttitudeEstimatorConfig attitude_config_;     ///< Attitude estimator configuration
  vineslam_core::AttitudeEstimator attitude_estimator_;        ///< Roll/pitch from gyro + accelerometer in base frame
  bool attitude_compensate_centripetal_ = true;                ///< Remove odometry centripetal acceleration (v * w) from the accelerometer
  Eigen::Matrix3d imu_to_base_ = Eigen::Matrix3d::Identity();  ///< Rotation from IMU frame to base frame (from TF)
  bool has_imu_to_base_ = false;                               ///< Whether imu_to_base_ was obtained from TF
  double last_odom_linear_vel_ = 0.0;                          ///< Latest odometry forward velocity [m/s]
  double last_odom_angular_vel_ = 0.0;
  bool gyro_bias_correction_ = false;  ///< Use the bias-corrected base_link yaw rate in the motion model
  double base_yaw_rate_ = 0.0;         ///< Latest bias-corrected yaw rate in base_link [rad/s]
  bool has_base_yaw_rate_ = false;     ///< Whether base_yaw_rate_ is available (IMU TF found)                         ///< Latest odometry yaw rate [rad/s]

  std::vector<std::future<void>> node_write_tasks_;  ///< Background writes of detached topological nodes

  double imu_max_gap_ = 0.5;           ///< Largest IMU message gap whose rotation is still integrated [s]
  double expected_imu_period_ = 0.05;  ///< Running estimate of the nominal IMU period [s]
  size_t imu_period_samples_ = 0;      ///< Samples used for the initial IMU period estimate

  std::string map_folder_;  ///> Folder where all map files are stored

  vineslam_core::Parameters core_params_;  ///> Core VineSLAM parameters

  // ============================================================================
  // FEATURE BUFFERS
  // ============================================================================

  std::vector<vineslam_core::Corner> latest_corners_;            ///< Latest corner features from LiDAR
  std::vector<vineslam_core::Planar> latest_planars_;            ///< Latest planar features from LiDAR
  std::vector<vineslam_core::Planar> latest_planars_less_flat_;  ///< Latest less-flat planar features
  /** @brief Which planar features the filter and the map use (lidar.planar_source) */
  enum class PlanarSource
  {
    FLAT,       ///< The flat planars of the extractor (v2)
    LESS_FLAT,  ///< The less-flat planars after a voxel filter (LeGO-LOAM-like, features at all ranges)
  } planar_source_ = PlanarSource::FLAT;
  double planar_voxel_size_ = 0.2;                ///< lidar.planar_voxel_size [m]
  int planar_max_points_ = 0;                     ///< lidar.planar_max_points (0 = no cap)
  size_t planars_input_ = 0;                      ///< Less-flat planars of the last scan before the voxel filter
  size_t planars_kept_ = 0;                       ///< ... and after it
  vineslam_core::SemiPlane latest_ground_plane_;  ///< Latest ground plane from LiDAR

  // LiDAR scan synchronisation (lidar.sync_features / lidar.align_to_update_time)
  bool sync_features_ = false;                          ///< Use only complete scans (all feature topics with the same stamp), each once
  bool align_to_update_time_ = false;                   ///< Move the scan to the robot frame at the odometry (update) time
  double scan_time_offset_ = 0.0;                       ///< Added to the scan stamp for the alignment [s]
  vineslam_core::FeatureScanAssembler scan_assembler_;  ///< Groups the feature topics by stamp
  vineslam_core::MotionBuffer motion_buffer_{ 2.0 };    ///< Dead-reckoning history (odometry + gyro yaw) for the alignment
  double dr_x_ = 0.0, dr_y_ = 0.0, dr_yaw_ = 0.0;       ///< Dead-reckoning pose fed to motion_buffer_
  struct LidarSyncStats
  {
    size_t waits_ = 0;         ///< Updates where the scan was newer than the odometry (kept for the next one)
    size_t aligned_ = 0;       ///< Scans moved to the update time
    size_t unaligned_ = 0;     ///< Scans outside the motion history (used as they are)
    double age_ms_ = 0.0;      ///< Update time minus scan time of the last scan [ms]
    double align_dxy_ = 0.0;   ///< Translation applied to the last scan [m]
    double align_dyaw_ = 0.0;  ///< Rotation applied to the last scan [rad]
  } sync_stats_;

  /**
   * @brief Takes the latest complete scan into latest_*, aligned to the update time when enabled
   * @return true if a new scan was taken
   */
  bool takeSyncedScan(const vineslam_core::Pose& odom_increment, const rclcpp::Time& timestamp);

  // ============================================================================
  // STATISTICS
  // ============================================================================

  size_t processed_updates_ = 0;       ///< Total number of filter updates processed
  size_t successful_updates_ = 0;      ///< Number of successful filter updates
  double last_processing_time_ = 0.0;  ///< Last processing time (ms)

  // ============================================================================
  // INITIALIZATION METHODS
  // ============================================================================

  /**
   * @brief Load ROS parameters and configure all components
   *
   * Declares and retrieves all ROS parameters, including frame IDs, particle filter
   * configuration, sensor model parameters, and GNSS datum coordinates.
   */
  void loadParameters();

  /**
   * @brief Initialize TF2 infrastructure
   *
   * Creates TF2 buffer, listener, and broadcaster for coordinate frame management.
   */
  void initializeTransforms();

  /**
   * @brief Initialize core localization components
   *
   * Creates GNSS and IMU measurement models with loaded configurations.
   * The particle filter is created later during initialization sequence.
   */
  void initializeCore();

  /**
   * @brief Save all map-related files before VineSLAM ends
   */
  void saveMapFiles();

  /**
   * @brief Load topological map from file
   */
  void loadTopologicalMap();

  /**
   * @brief Create new topological empty map
   */
  void createTopologicalMap();

  /**
   * @brief Initialize LiDAR measurement model
   */
  void initializeLiDARModel();

  /**
   * @brief Initialize feature mapper for online mapping
   */
  void initializeFeatureMapper();

  /**
   * @brief Initialize ROS publishers and subscribers
   *
   * Sets up all ROS communication channels for sensor inputs and localization outputs.
   */
  void initializeRosInterface();

  // ============================================================================
  // SENSOR CALLBACKS
  // ============================================================================

  /**
   * @brief IMU data callback
   *
   * Extracts roll and pitch angles from IMU orientation quaternion and updates
   * the IMU measurement model. Only processes data after filter initialization.
   *
   * @param msg IMU message containing orientation, angular velocity, and linear acceleration
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /**
   * @brief Rotate an IMU sample to the base frame (via TF) and update the attitude estimator
   * @param msg IMU message
   */
  void updateAttitude(const sensor_msgs::msg::Imu& msg);

  /**
   * @brief Detach far-away topological nodes and write/free them on a background task
   *
   * Detaching happens on the calling thread, so the background task only touches memory the
   * map no longer references (no data race with localization/mapping). Also collects
   * finished tasks and logs write failures.
   *
   * @param nodes_to_delete Nodes returned by TopologicalMap::deactivateNodes()
   */
  void releaseNodesInBackground(const std::vector<vineslam_core::vertex_t>& nodes_to_delete);

  /**
   * @brief Block until all background node writes have finished
   */
  void waitForNodeWrites();

  /**
   * @brief GNSS position callback
   *
   * Converts geodetic coordinates (lat/lon/alt) to local NED frame, establishes
   * GNSS origin on first valid message, and creates GNSS measurements for the
   * particle filter. Requires heading data to be available first.
   *
   * @param msg NavSatFix message containing latitude, longitude, altitude, and covariance
   */
  void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

  /**
   * @brief GNSS heading callback
   *
   * Receives GNSS-based heading measurements (e.g., from dual-antenna GPS).
   * Applies configured heading offset and tracks initial calibration offset.
   *
   * @param msg Vector3Stamped message with heading in z component (degrees)
   */
  void gpsHeadingCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);

  /**
   * @brief Odometry callback (primary sensor input)
   *
   * Processes wheel odometry for motion prediction. Establishes odometry origin
   * on first message. Triggers particle filter initialization when ready.
   * Transforms odometry to map frame and performs localization updates.
   *
   * @param msg Odometry message containing pose and twist in odometry frame
   */
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  // ============================================================================
  // FEATURE CALLBACKS (Placeholder for future LiDAR integration)
  // ============================================================================

  /**
   * @brief Corner features callback
   *
   * Receives corner features extracted from LiDAR point cloud.
   * Currently stores for future use; geometric matching not yet implemented.
   *
   * @param msg PointCloud2 message containing corner feature points
   */
  void cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Planar features callback
   *
   * Receives planar (flat surface) features from LiDAR.
   * Currently stores for future use; geometric matching not yet implemented.
   *
   * @param msg PointCloud2 message containing planar feature points
   */
  void planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Less-flat planar features callback
   *
   * Receives additional planar features with relaxed flatness criteria.
   * Currently stores for future use; geometric matching not yet implemented.
   *
   * @param msg PointCloud2 message containing less-flat planar feature points
   */
  void planarsLessFlatCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void lessSharpCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void outliersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void lessFlatLegoCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Ground plane callback
   *
   * Receives ground plane points from LiDAR processing.
   * Currently stores for future use; ground constraint not yet implemented.
   *
   * @param msg PointCloud2 message containing ground plane points
   */
  void groundPlaneCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  // ============================================================================
  // PARTICLE FILTER INITIALIZATION
  // ============================================================================

  /**
   * @brief Initialize particle filter at odometry origin
   *
   * Called when GNSS is disabled. Initializes the particle filter at pose [0,0,0]
   * with particles distributed according to initial uncertainty.
   */
  void initializeParticleFilterAtOrigin();

  /**
   * @brief Initialize particle filter using first GNSS measurement
   *
   * Called when GNSS is enabled. Initializes the particle filter at the first
   * valid GNSS position and heading, establishing the map frame origin.
   */
  void initializeParticleFilterUsingGNSS();

  /**
   * @brief Initialize particle filter from a pose stored in a file
   *
   * Used in localization-only mode if the user saves the last robot pose
   * of a fixed pose in a file
   */
  void initializeParticleFilterFromFile(const std::string& path);

  /**
   * @brief Initialize the localization system in localization-only mode
   *
   * Configures and initializes the particle filter based on the selected initialization
   * method. Supports three initialization modes: interactive marker for manual pose
   * selection, automatic initialization from last saved pose, or fixed pose initialization.
   *
   * The initialization type is determined by core_params_.initialization_type_:
   * - Type 0: Interactive marker - Creates a 6-DOF marker in RViz for manual pose selection
   *           (requires user interaction, initialized_ = false until pose is set)
   * - Type 1: Last pose - Automatically loads pose from "vineslam_last_pose.txt"
   *           (requires user interaction via menu, initialized_ = false until confirmed)
   * - Type 2: Fixed pose - Automatically loads and initializes from "vineslam_fixed_pose.txt"
   *           (fully automatic, initialized_ = true immediately)
   *
   * @note Type 0 and 1 require subsequent user action to complete initialization
   * @note Type 2 provides immediate autonomous initialization
   * @note Invalid initialization types (not 0, 1, or 2) will log a warning and not initialize
   *
   * @see setupInitializationMarker() for interactive marker creation
   * @see initializeParticleFilterFromFile() for file-based initialization
   */
  void initializeLocalizationOnlyMode();
  vineslam_core::Pose initial_imarker_pose_;

  // ============================================================================
  // LOCALIZATION UPDATE
  // ============================================================================

  /**
   * @brief Perform complete localization update cycle
   *
   * Executes the full particle filter update:
   * 1. Compute odometry increment in map frame
   * 2. Predict particle poses using motion model
   * 3. Update particle weights using available measurement models (GNSS, IMU)
   * 4. Resample particles if necessary
   * 5. Publish pose estimate, particles, path, and statistics
   *
   * @param current_odom_transformed Current odometry pose in map frame
   * @param timestamp ROS timestamp for output messages
   */
  void performLocalizationUpdate(vineslam_core::Pose current_odom_transformed, const rclcpp::Time& timestamp);

  /**
   * @brief Check if pose should be published based on rate limiting
   *
   * Prevents excessive publishing by enforcing maximum publish rate.
   *
   * @return true if sufficient time has elapsed since last publication
   */
  bool shouldPublishUpdate() const;

  // ========================================================================
  // Feature Mapping
  // ========================================================================

  /**
   * @brief Perform feature mapping into global map
   * @param robot_pose Current robot pose estimate
   */
  void performMapping(bool direct_insert = false);

  /**
   * @brief Publish mapping statistics
   */
  void publishMappingStats();

  // ============================================================================
  // PUBLISHING
  // ============================================================================

  /**
   * @brief Publish estimated pose with covariance
   *
   * Publishes the weighted mean pose from particle filter with uncertainty
   * represented as a 6x6 covariance matrix. Also publishes TF transform if enabled.
   *
   * @param timestamp ROS timestamp for the pose message
   */
  void publishPose(const rclcpp::Time& timestamp);

  /**
   * @brief Publish accumulated trajectory path
   *
   * Publishes the full history of estimated poses as a Path message for
   * visualization in RViz. Useful for trajectory analysis.
   *
   * @param timestamp ROS timestamp for the path message
   */
  void publishPath(const rclcpp::Time& timestamp);

  /**
   * @brief Publish particle cloud for visualization
   *
   * Publishes all particle poses as a PoseArray for visualization in RViz.
   * Useful for debugging particle filter convergence and divergence.
   *
   * @param timestamp ROS timestamp for the particle array message
   */
  void publishParticles(const rclcpp::Time& timestamp);

  /**
   * @brief Publish filter statistics in JSON format
   *
   * Publishes comprehensive filter statistics including effective sample size,
   * weight variance, pose uncertainty, update rates, and processing time.
   */
  void publishStats();

  /**
   * @brief Publish TF transform from base_link to map
   *
   * Broadcasts the inverse of the estimated pose as a TF transform, allowing
   * RViz and other tools to visualize the map in the correct position.
   *
   * @param pose Estimated robot pose in map frame
   * @param timestamp ROS timestamp for the transform
   */
  void publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp);

  /**
   * @brief Publish 3D and topological maps
   *
   * @param timestamp ROS timestamp for the particle array message
   */
  void publishMaps(const rclcpp::Time& timestamp);

  /**
   * @brief Evaluates and publishes the current localization state based on particle uncertainty
   *
   * This method assesses the quality of localization by examining the pose uncertainty
   * from the particle filter statistics. The state is determined by comparing XYZ position
   * and yaw uncertainties against configured thresholds.
   *
   * Published states:
   * - "VINESLAM_INITIALIZING": System not yet initialized
   * - "VINESLAM_OK": Localization operating within acceptable uncertainty bounds
   * - "VINESLAM_ERROR": Uncertainty exceeds configured thresholds, localization may be lost
   */
  void publishLocalizationState() const;

  std_msgs::msg::ColorRGBA getCorrespondenceColor(float distance) const;
  void publishCorrespondences(const rclcpp::Time& timestamp);

  // ============================================================================
  // INTERACTIVE MARKERS
  // ============================================================================

  /**
   * @brief Setup the interactive marker for manual initialization of the robot pose
   *
   * Creates a 6-DOF interactive marker that allows the user to manually set the initial
   * robot pose in RViz. The marker is initialized at the GNSS pose if available, otherwise
   * at the origin. The marker includes menu entries for setting the pose and republishing
   * global maps.
   */
  void setupInitializationMarker();

  /**
   * @brief Create a 6-DOF interactive marker for pose manipulation in RViz
   *
   * Constructs an interactive marker with 6 degrees of freedom (translation in x, y, z
   * and rotation around x, y, z axes) that allows users to manually manipulate the robot
   * pose in RViz. The marker is initialized at the specified pose and includes visual
   * controls for each axis of movement and rotation.
   *
   * @param[out] imarker Reference to the interactive marker message to be populated
   * @param[in] pose Initial 6-DOF pose (x, y, z, roll, pitch, yaw) for the marker
   * @param[in] marker_name Unique identifier name for the interactive marker
   *
   * @see setupInitializationMarker() for usage example
   * @see iMarkerCallback() for handling marker pose updates
   */
  void make6DofMarker(visualization_msgs::msg::InteractiveMarker& imarker, vineslam_core::Pose pose, std::string marker_name);

  /**
   * @brief Callback function for interactive marker pose updates
   *
   * Called whenever the user moves the interactive marker in RViz. Updates the map's
   * active nodes based on the new pose, deallocates nodes that are no longer needed,
   * and publishes the updated transform and maps.
   *
   * @param feedback Shared pointer to the interactive marker feedback message containing
   *                 the updated pose and orientation
   */
  void iMarkerCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback);

  /**
   * @brief Callback function for interactive marker menu entries
   *
   * Handles menu selections from the interactive marker's right-click context menu.
   *
   * @param feedback Shared pointer to the interactive marker feedback message containing
   *                 the menu selection and current marker pose
   */
  void iMenuCallback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback);

  // ============================================================================
  // CONVERSION UTILITIES
  // ============================================================================

  /**
   * @brief Convert ROS PointCloud2 to internal Corner features
   *
   * @param msg Input PointCloud2 message
   * @param corners Output vector of Corner features
   * @return true if conversion successful, false on error
   */
  bool pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners);

  /**
   * @brief Convert ROS PointCloud2 to internal Planar features
   *
   * @param msg Input PointCloud2 message
   * @param planars Output vector of Planar features
   * @return true if conversion successful, false on error
   */
  bool pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars);

  /**
   * @brief Convert ROS PointCloud2 to internal SemiPlane (ground plane)
   *
   * @param msg Input PointCloud2 message
   * @param ground_plane Output SemiPlane structure
   * @return true if conversion successful, false on error
   */
  bool pointCloudToGroundPlane(const sensor_msgs::msg::PointCloud2::SharedPtr msg, vineslam_core::SemiPlane& ground_plane);

  /**
   * @brief Convert ROS Odometry message to internal Pose
   *
   * Extracts position (x, y, z) and orientation (roll, pitch, yaw) from
   * the odometry message pose field.
   *
   * @param msg Input Odometry message
   * @return Internal Pose representation
   */
  vineslam_core::Pose odomMsgToPose(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief Convert internal Pose to ROS Pose message
   *
   * Converts position and RPY orientation to ROS Pose with quaternion.
   *
   * @param pose Input internal Pose
   * @return ROS Pose message
   */
  geometry_msgs::msg::Pose poseToGeometryMsg(const vineslam_core::Pose& pose);

  /**
   * @brief Convert internal Pose to ROS Odometry message
   *
   * Creates an Odometry message with pose field populated from internal Pose.
   * Twist field is left empty (zeros).
   *
   * @param pose Input internal Pose
   * @return ROS Odometry message
   */
  nav_msgs::msg::Odometry poseToOdometryMsg(const vineslam_core::Pose& pose);

  /**
   * @brief Convert internal Pose uncertainty to ROS covariance matrix
   *
   * Creates a 6x6 covariance matrix (as 36-element array) with diagonal
   * elements set from pose uncertainty. Off-diagonal elements are zero.
   *
   * @param uncertainty Internal Pose representing standard deviations
   * @return 36-element array representing 6x6 covariance matrix (row-major)
   */
  std::array<double, 36> covarianceFromPose(const vineslam_core::Pose& uncertainty);

  // ============================================================================
  // COORDINATE TRANSFORMATIONS
  // ============================================================================

  /**
   * @brief Look up coordinate transform using TF2
   *
   * @param source_frame Source coordinate frame ID
   * @param target_frame Target coordinate frame ID
   * @param timestamp Time at which to get the transform
   * @param transform Output transform (if successful)
   * @return true if transform found, false if lookup failed
   */
  bool getTransform(const std::string& source_frame, const std::string& target_frame, const rclcpp::Time& timestamp, geometry_msgs::msg::TransformStamped& transform);

  /**
   * @brief Transform odometry pose from odometry frame to map frame
   *
   * Applies the transformation: T_map = T_odom_origin^-1 * T_odom
   * This transforms the raw odometry measurements into the global map frame
   * established at initialization (either [0,0] or first GNSS position).
   *
   * @param odom_pose Odometry pose in odometry frame
   * @return Transformed pose in map frame
   */
  vineslam_core::Pose transformOdomToMapFrame(const vineslam_core::Pose& odom_pose);

  /**
   * @brief Transform IMU data (angular velocity, linear accelearion and orientation) from NED to ENU
   *
   * @param imu_msg IMU sensor msg to be transformed
   */
  void transformIMUNedToEnu(sensor_msgs::msg::Imu& imu_msg);

  // ============================================================================
  // STATISTICS & MONITORING
  // ============================================================================

  /**
   * @brief Update processing time statistics with exponential moving average
   *
   * @param processing_time Latest processing time in milliseconds
   */
  void updateProcessingStats(double processing_time);

  /**
   * @brief Generate comprehensive statistics as JSON string
   *
   * Creates a JSON-formatted string containing filter statistics including:
   * - Update counts and success rate
   * - Processing time statistics
   * - Effective sample size
   * - Pose uncertainty
   * - Particle weight statistics
   *
   * @return JSON string with statistics
   */
  std::string generateStatsJson() const;
};

}  // namespace vineslam_ros
