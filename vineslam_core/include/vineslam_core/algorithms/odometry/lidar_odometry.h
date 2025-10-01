#pragma once

#include <vineslam_core/algorithms/odometry/feature_matcher.h>
#include <vineslam_core/algorithms/odometry/scan_optimizer.h>
#include <vineslam_core/algorithms/odometry/transform_accumulator.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <memory>
#include <vector>

namespace vineslam_core
{

/**
 * @brief Configuration for LiDAR odometry
 */
struct LidarOdometryConfig
{
  // Feature matcher configuration
  FeatureMatcherConfig matcher_config_;

  // Scan optimizer configuration
  ScanOptimizerConfig optimizer_config_;

  // Motion model
  bool use_constant_velocity_model_ = false;  ///< Use previous motion as initial guess

  // Minimum correspondences required
  int min_corner_correspondences_ = 10;  ///< Minimum corner matches
  int min_planar_correspondences_ = 50;  ///< Minimum planar matches

  // Outlier rejection
  float max_correspondence_ratio_ = 0.8f;  ///< Max ratio of correspondences vs features
};

/**
 * @brief Result of LiDAR odometry computation
 */
struct LidarOdometryResult
{
  Pose incremental_pose_;  ///< Transformation from previous to current frame
  Pose accumulated_pose_;  ///< Cumulative transformation from first frame

  int corner_correspondences_;  ///< Number of corner matches used
  int planar_correspondences_;  ///< Number of planar matches used

  bool converged_;      ///< Whether optimization converged
  bool is_degenerate_;  ///< Whether degeneracy was detected
  bool success_;        ///< Overall success flag

  float optimization_time_ms_;  ///< Time spent in optimization (milliseconds)
  float total_time_ms_;         ///< Total processing time (milliseconds)

  LidarOdometryResult()
    : incremental_pose_(0, 0, 0, 0, 0, 0), accumulated_pose_(0, 0, 0, 0, 0, 0), corner_correspondences_(0), planar_correspondences_(0), converged_(false), is_degenerate_(false), success_(false), optimization_time_ms_(0.0f), total_time_ms_(0.0f)
  {
  }
};

/**
 * @brief LiDAR odometry using scan-to-scan matching
 *
 * Computes frame-to-frame motion estimate using geometric feature matching
 * between consecutive LiDAR scans. Tracks both incremental and accumulated
 * transformations.
 *
 * @example
 * ```cpp
 * LidarOdometryConfig config;
 * LidarOdometry odometry(config);
 *
 * // Process first frame
 * LidarOdometryResult result;
 * odometry.computeOdometry(corners1, planars1, result);
 *
 * // Process subsequent frames
 * odometry.computeOdometry(corners2, planars2, result);
 * std::cout << "Motion: " << result.incremental_pose_.x_ << ", "
 *           << result.incremental_pose_.y_ << std::endl;
 * ```
 */
class LidarOdometry
{
public:
  /**
   * @brief Constructor with configuration
   * @param config LiDAR odometry configuration
   */
  explicit LidarOdometry(const LidarOdometryConfig& config);

  /**
   * @brief Compute odometry from current frame features
   *
   * Main processing function that:
   * 1. On first frame: initializes with identity transform
   * 2. On subsequent frames:
   *    - Finds correspondences with previous frame
   *    - Optimizes transformation
   *    - Accumulates motion
   *
   * @param current_corners Current frame corner features
   * @param current_planars Current frame planar features
   * @param result Output odometry result
   * @return True if processing succeeded
   */
  bool computeOdometry(const std::vector<Corner>& current_corners, const std::vector<Planar>& current_planars, LidarOdometryResult& result);

  /**
   * @brief Reset odometry to initial state
   *
   * Clears all accumulated transforms and previous frame data
   */
  void reset();

  /**
   * @brief Update configuration
   * @param config New configuration
   */
  void updateConfig(const LidarOdometryConfig& config);

  /**
   * @brief Get current configuration
   */
  LidarOdometryConfig getConfig() const
  {
    return config_;
  }

  /**
   * @brief Check if odometry is initialized (has processed at least one frame)
   */
  bool isInitialized() const
  {
    return is_initialized_;
  }

  /**
   * @brief Get accumulated pose
   */
  Pose getAccumulatedPose() const;

  /**
   * @brief Get processing statistics
   */
  struct Stats
  {
    size_t total_frames_processed_;  ///< Total frames processed
    size_t successful_frames_;       ///< Frames with successful odometry
    size_t failed_frames_;           ///< Frames that failed

    float avg_corner_correspondences_;  ///< Average corner matches per frame
    float avg_planar_correspondences_;  ///< Average planar matches per frame
    float avg_optimization_time_ms_;    ///< Average optimization time
    float avg_total_time_ms_;           ///< Average total processing time

    size_t degenerate_frames_;  ///< Frames with degeneracy detected

    Stats() : total_frames_processed_(0), successful_frames_(0), failed_frames_(0), avg_corner_correspondences_(0.0f), avg_planar_correspondences_(0.0f), avg_optimization_time_ms_(0.0f), avg_total_time_ms_(0.0f), degenerate_frames_(0)
    {
    }
  };

  Stats getStats() const
  {
    return stats_;
  }

  /**
   * @brief Reset statistics
   */
  void resetStats();

private:
  LidarOdometryConfig config_;

  // Previous frame features for matching
  std::vector<Corner> previous_corners_;
  std::vector<Planar> previous_planars_;

  // Processing components
  std::unique_ptr<FeatureMatcher> feature_matcher_;
  std::unique_ptr<ScanOptimizer> scan_optimizer_;
  std::unique_ptr<TransformAccumulator> transform_accumulator_;

  // State tracking
  bool is_initialized_;
  Pose last_incremental_pose_;  // For velocity model

  Stats stats_;

  /**
   * @brief Get initial guess for optimization
   *
   * Returns:
   * - Identity transform if no velocity model
   * - Last incremental pose if using constant velocity model
   *
   * @return Initial pose estimate
   */
  Pose getInitialGuess() const;

  /**
   * @brief Update previous frame with current features
   * @param corners Current frame corners
   * @param planars Current frame planars
   */
  void updatePreviousFrame(const std::vector<Corner>& corners, const std::vector<Planar>& planars);

  /**
   * @brief Update processing statistics
   * @param result Latest odometry result
   */
  void updateStats(const LidarOdometryResult& result);

  /**
   * @brief Validate correspondences
   *
   * Checks if enough correspondences were found for reliable odometry
   *
   * @param corner_corresp Corner correspondences
   * @param planar_corresp Planar correspondences
   * @return True if correspondences are sufficient
   */
  bool validateCorrespondences(const std::vector<CornerCorrespondence>& corner_corresp, const std::vector<PlanarCorrespondence>& planar_corresp) const;
};

}  // namespace vineslam_core
