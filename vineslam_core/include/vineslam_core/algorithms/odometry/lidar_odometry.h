/**
 * @file lidar_odometry.h
 * @brief LiDAR-based scan-to-scan odometry using LeGO-LOAM algorithm
 *
 * This file implements the feature association and odometry estimation
 * component from LeGO-LOAM, providing frame-to-frame motion estimation
 * using corner and planar features extracted from 3D LiDAR scans.
 *
 * @author VineSLAM Development Team
 * @date 2025
 */

#ifndef VINESLAM_CORE_ALGORITHMS_ODOMETRY_LIDAR_ODOMETRY_H
#define VINESLAM_CORE_ALGORITHMS_ODOMETRY_LIDAR_ODOMETRY_H

#include <vineslam_core/algorithms/odometry/feature_matcher.h>
#include <vineslam_core/algorithms/odometry/transform_accumulator.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <Eigen/Dense>
#include <memory>
#include <vector>
#include <chrono>

namespace vineslam_core
{

/**
 * @struct LidarOdometryConfig
 * @brief Configuration parameters for LiDAR odometry estimation
 */
struct LidarOdometryConfig
{
  /** @brief Feature matcher configuration */
  FeatureMatcherConfig matcher_config_;

  /** @brief Use constant velocity model for initial guess */
  bool use_constant_velocity_model_ = true;

  /** @brief Minimum number of corner correspondences required */
  size_t min_corner_correspondences_ = 10;

  /** @brief Minimum number of planar correspondences required */
  size_t min_planar_correspondences_ = 100;

  /** @brief Maximum optimization iterations for surface features */
  int max_surf_iterations_ = 25;

  /** @brief Maximum optimization iterations for corner features */
  int max_corner_iterations_ = 25;

  /** @brief Rotation convergence threshold (degrees) */
  float rotation_convergence_threshold_ = 0.1f;

  /** @brief Translation convergence threshold (cm) */
  float translation_convergence_threshold_ = 0.1f;

  /** @brief Eigenvalue threshold for degeneracy detection */
  float degeneracy_eigenvalue_threshold_ = 10.0f;

  /** @brief Weight scaling factor for Huber-like loss */
  float huber_scale_factor_ = 1.8f;

  /** @brief Minimum weight threshold */
  float min_weight_threshold_ = 0.1f;

  /** @brief Residual scaling factor */
  float residual_scale_ = 0.05f;

  /**
   * @brief Default constructor with sensible defaults
   */
  LidarOdometryConfig() = default;
};

/**
 * @struct LidarOdometryResult
 * @brief Results from a single odometry estimation step
 */
struct LidarOdometryResult
{
  /** @brief Frame-to-frame incremental transformation */
  Pose incremental_pose_;

  /** @brief Accumulated odometry since initialization */
  Pose accumulated_pose_;

  /** @brief Number of corner feature correspondences used */
  size_t corner_correspondences_ = 0;

  /** @brief Number of planar feature correspondences used */
  size_t planar_correspondences_ = 0;

  /** @brief Optimization time in milliseconds */
  double optimization_time_ms_ = 0.0;

  /** @brief Whether degeneracy was detected */
  bool is_degenerate_ = false;

  /** @brief Whether odometry estimation succeeded */
  bool success_ = false;

  /**
   * @brief Default constructor
   */
  LidarOdometryResult() = default;
};

/**
 * @struct LidarOdometryStats
 * @brief Statistics tracking for odometry performance
 */
struct LidarOdometryStats
{
  /** @brief Total frames processed */
  size_t total_frames_processed_ = 0;

  /** @brief Number of successful odometry estimates */
  size_t successful_frames_ = 0;

  /** @brief Number of failed odometry estimates */
  size_t failed_frames_ = 0;

  /** @brief Number of frames with detected degeneracy */
  size_t degenerate_frames_ = 0;

  /** @brief Average corner correspondences per frame */
  double avg_corner_correspondences_ = 0.0;

  /** @brief Average planar correspondences per frame */
  double avg_planar_correspondences_ = 0.0;

  /** @brief Average optimization time in milliseconds */
  double avg_optimization_time_ms_ = 0.0;

  /** @brief Average total processing time in milliseconds */
  double avg_total_time_ms_ = 0.0;

  /**
   * @brief Default constructor
   */
  LidarOdometryStats() = default;
};

/**
 * @class LidarOdometry
 * @brief LiDAR scan-to-scan odometry using LeGO-LOAM algorithm
 *
 * This class implements the feature association and odometry estimation
 * component from LeGO-LOAM. It performs frame-to-frame motion estimation
 * using corner and planar features through a two-phase iterative optimization:
 *
 * 1. **Surface Phase**: Optimizes roll, yaw, and ty using planar features
 * 2. **Corner Phase**: Optimizes pitch, tx, and tz using edge features
 *
 * The algorithm includes:
 * - Point-to-plane matching for planar features
 * - Point-to-line matching for corner features
 * - Degeneracy detection using eigenvalue analysis
 * - Huber-like robust weighting
 * - Transform accumulation for global odometry
 *
 * @note This implementation preserves the exact mathematical formulations
 *       from the original LeGO-LOAM paper for compatibility and performance.
 *
 * Reference: Shan, T., & Englot, B. (2018). LeGO-LOAM: Lightweight and
 *            Ground-Optimized Lidar Odometry and Mapping on Variable Terrain.
 *            IEEE/RSJ IROS.
 */
class LidarOdometry
{
public:
  /**
   * @brief Constructor with configuration
   * @param config Configuration parameters for odometry estimation
   */
  explicit LidarOdometry(const LidarOdometryConfig& config);

  /**
   * @brief Compute odometry from current frame features
   *
   * Estimates the frame-to-frame transformation by matching current features
   * against the previous frame using the LeGO-LOAM two-phase optimization.
   *
   * @param current_corners Corner features from current frame
   * @param current_planars Planar features from current frame
   * @param result Output odometry result
   * @return True if odometry estimation succeeded, false otherwise
   *
   * @note First frame initializes the system and returns identity transform
   */
  bool computeOdometry(const std::vector<Corner>& current_corners, const std::vector<Planar>& current_planars, LidarOdometryResult& result);

  /**
   * @brief Update configuration parameters
   * @param config New configuration to apply
   */
  void updateConfig(const LidarOdometryConfig& config);

  /**
   * @brief Get current configuration
   * @return Current configuration parameters
   */
  LidarOdometryConfig getConfig() const;

  /**
   * @brief Get odometry statistics
   * @return Current statistics
   */
  LidarOdometryStats getStats() const;

  /**
   * @brief Reset odometry to initial state
   *
   * Clears all accumulated transforms and resets to uninitialized state.
   */
  void reset();

private:
  /**
   * @brief Optimize transformation using surface features
   *
   * Solves for roll, yaw, and ty parameters using point-to-plane residuals.
   * This is the first phase of the LeGO-LOAM optimization.
   *
   * @param correspondences Planar feature correspondences
   * @param iter_count Current iteration number
   * @return True if optimization should continue, false if converged
   */
  bool calculateTransformationSurf(const std::vector<PlanarCorrespondence>& correspondences, int iter_count);

  /**
   * @brief Optimize transformation using corner features
   *
   * Solves for pitch, tx, and tz parameters using point-to-line residuals.
   * This is the second phase of the LeGO-LOAM optimization.
   *
   * @param correspondences Corner feature correspondences
   * @param iter_count Current iteration number
   * @return True if optimization should continue, false if converged
   */
  bool calculateTransformationCorner(const std::vector<CornerCorrespondence>& correspondences, int iter_count);

  /**
   * @brief Integrate incremental transformation into accumulated odometry
   *
   * Composes the current frame transformation with the accumulated transform
   * using proper rotation and translation composition.
   */
  void integrateTransformation();

  /**
   * @brief Accumulate rotation using LeGO-LOAM composition
   *
   * Performs complex rotation composition accounting for gimbal lock and
   * proper Euler angle composition.
   *
   * @param cx Current accumulated roll
   * @param cy Current accumulated pitch
   * @param cz Current accumulated yaw
   * @param lx Incremental roll
   * @param ly Incremental pitch
   * @param lz Incremental yaw
   * @param ox Output accumulated roll
   * @param oy Output accumulated pitch
   * @param oz Output accumulated yaw
   */
  void accumulateRotation(float cx, float cy, float cz, float lx, float ly, float lz, float& ox, float& oy, float& oz);

  /**
   * @brief Transform point to start-of-scan frame
   *
   * @param point Point in current frame
   * @param transform Current transformation parameters [rx,ry,rz,tx,ty,tz]
   * @return Point in start-of-scan frame
   */
  Point transformToStart(const Point& point, const float transform[6]) const;

  /**
   * @brief Convert transform array to Pose object
   * @param transform Transform array [rx,ry,rz,tx,ty,tz]
   * @return Pose object
   */
  Pose arrayToPose(const float transform[6]) const;

  /**
   * @brief Convert radians to degrees
   * @param radians Angle in radians
   * @return Angle in degrees
   */
  float rad2deg(float radians) const;

  /**
   * @brief Update internal statistics
   * @param result Latest odometry result
   */
  void updateStats(const LidarOdometryResult& result);

  /** @brief Configuration parameters */
  LidarOdometryConfig config_;

  /** @brief Feature matcher for correspondence finding */
  std::unique_ptr<FeatureMatcher> matcher_;

  /** @brief Transform accumulator for velocity model */
  TransformAccumulator transform_accumulator_;

  /** @brief Previous frame corner features */
  std::vector<Corner> prev_corners_;

  /** @brief Previous frame planar features */
  std::vector<Planar> prev_planars_;

  /** @brief Current frame transformation [rx,ry,rz,tx,ty,tz] */
  float transform_cur_[6];

  /** @brief Accumulated transformation [rx,ry,rz,tx,ty,tz] */
  float transform_sum_[6];

  /** @brief Degeneracy correction matrix (6x6) */
  Eigen::MatrixXf matP_;

  /** @brief Whether system is initialized */
  bool initialized_;

  /** @brief Whether degeneracy was detected in last frame */
  bool is_degenerate_;

  /** @brief Performance statistics */
  LidarOdometryStats stats_;
};

}  // namespace vineslam_core

#endif  // VINESLAM_CORE_ALGORITHMS_ODOMETRY_LIDAR_ODOMETRY_H
