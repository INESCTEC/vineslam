/**
 * @file ground_detector.h
 * @brief Ground plane detection and removal from LiDAR point clouds
 */

#pragma once

#include <vineslam_core/algorithms/lidar_processing/range_projector.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/algorithms/filters/ransac.h>
#include <vineslam_core/algorithms/filters/convex_hull.h>

#include <vector>
#include <Eigen/Dense>

namespace vineslam_core
{

/**
 * @brief Configuration parameters for ground detection
 */
struct GroundDetectorConfig
{
  /// @brief Ground plane angle threshold (radians)
  float ground_angle_threshold_ = 0.052f;  // ~3 degrees

  /// @brief Index of scan line used for ground detection
  int ground_scan_idx_ = 7;

  /// @brief RANSAC iterations for ground plane fitting
  int ransac_iterations_ = 100;

  /// @brief RANSAC distance threshold for ground plane
  float ransac_distance_threshold_ = 0.25f;

  /// @brief Minimum area for valid ground plane
  float min_ground_area_ = 0.0f;

  /// @brief Sensor height above ground [m] for ground point filtering: ground points must be more
  /// than half of it below the sensor. 0 disables the filter (default)
  float ground_height_threshold_ = 0.0f;

  /// @brief Use flat ground detection (stricter criteria)
  bool use_flat_ground_detection_ = true;

  /// @brief Use ransac filtering (stricter criteria)
  bool use_ransac_filtering_ = false;

  /// @brief Maximum number of ground points - filtered with voxelization (0 means no limit)
  int max_ground_points_ = 250;

  /// @brief Voxel size (meters) for ground plane voxelization
  float ground_voxel_size_ = 0.2f;

  /// @brief LeGO-LOAM ground mask (v3 S4): every pair of rows below ground_scan_idx_ within this
  /// angle [rad] is marked as ground for the segmentation (LeGO-LOAM: 10 deg), instead of only the
  /// ground points kept after the downsampling (at most max_ground_points_). The ground points of the
  /// ground plane are unchanged. <= 0: off (v2)
  float lego_mask_angle_threshold_ = 0.0f;
};

/**
 * @brief Ground detection results
 */
struct GroundDetectionResult
{
  /// @brief Detected ground plane as semi-plane
  SemiPlane ground_plane_;

  /// @brief Raw ground points before filtering
  std::vector<Point> raw_ground_points_;

  /// @brief Filtered ground points (RANSAC inliers)
  std::vector<Point> filtered_ground_points_;

  /// @brief Ground mask matrix (same size as range image)
  Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic> ground_mask_;

  /// @brief Number of detected ground points
  size_t ground_point_count_ = 0;

  /// @brief Whether ground plane detection was successful
  bool is_valid_ = false;

  /**
   * @brief Reset detection results
   * @param rows Number of vertical scan lines
   * @param cols Number of horizontal scan points
   */
  void reset(int rows, int cols);
};

/**
 * @brief Detects and removes ground plane from omnidirectional LiDAR data
 *
 * Implements ground plane detection using range image analysis and
 * vertical angle thresholds. Provides both flat and general ground
 * detection modes with RANSAC-based plane fitting and validation.
 */
class GroundDetector
{
public:
  /**
   * @brief Constructor
   * @param config Ground detection configuration
   */
  explicit GroundDetector(const GroundDetectorConfig& config);

  /**
   * @brief Destructor
   */
  ~GroundDetector() = default;

  /**
   * @brief Detect ground plane from range image
   * @param range_image Input range image structure
   * @param result Output ground detection results
   * @return True if ground plane successfully detected
   */
  bool detectGroundPlane(const RangeImage& range_image, GroundDetectionResult& result);

  /**
   * @brief Apply coordinate transformation to detection results
   * @param result Ground detection results to transform
   * @param transform Transformation matrix
   */
  void transformGroundPlane(GroundDetectionResult& result, const Tf& transform);

  /**
   * @brief Get current configuration
   * @return Current ground detector configuration
   */
  const GroundDetectorConfig& getConfig() const
  {
    return config_;
  }

  /**
   * @brief Update configuration parameters
   * @param config New configuration parameters
   */
  void updateConfig(const GroundDetectorConfig& config);

private:
  /// @brief Ground detection configuration
  GroundDetectorConfig config_;

  /**
   * @brief Extract ground points using flat ground criteria
   * @param range_image Input range image
   * @param ground_points Output vector of ground points
   * @param ground_indices Output vector of ground point indices
   */
  void extractFlatGroundPoints(const RangeImage& range_image, std::vector<Point>& ground_points, std::vector<Point>& ground_indices, std::vector<Point>& lego_mask_indices);

  /**
   * @brief Extract ground points using general ground criteria
   * @param range_image Input range image
   * @param ground_points Output vector of ground points
   * @param ground_indices Output vector of ground point indices
   */
  void extractGroundPoints(const RangeImage& range_image, std::vector<Point>& ground_points, std::vector<Point>& ground_indices);

  /**
   * @brief Filter ground points using RANSAC plane fitting
   * @param raw_points Input raw ground points
   * @param filtered_points Output RANSAC-filtered points
   * @return True if filtering successful
   */
  bool filterGroundPointsWithRansac(const std::vector<Point>& raw_points, std::vector<Point>& filtered_points);

  /**
   * @brief Create ground plane semi-plane from filtered points
   * @param filtered_points Input filtered ground points
   * @param ground_plane Output ground semi-plane
   * @return True if semi-plane creation successful
   */
  bool createGroundSemiPlane(const std::vector<Point>& filtered_points, SemiPlane& ground_plane);

  /**
   * @brief Mark ground points in ground mask matrix
   * @param ground_indices Vector of ground point indices
   * @param ground_mask Output ground mask matrix
   */
  void markGroundPoints(const std::vector<Point>& ground_indices, Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask);

  /**
   * @brief Validate detected ground plane consistency
   * @param ground_plane Ground plane to validate
   * @return True if ground plane is consistent
   */
  bool validateGroundPlane(const SemiPlane& ground_plane) const;

  /**
   * @brief Calculate vertical angle between two points
   * @param lower_pt Lower point in scan line
   * @param upper_pt Upper point in scan line
   * @return Vertical angle in radians
   */
  float calculateVerticalAngle(const Point& lower_pt, const Point& upper_pt) const;

  /**
   * @brief Check if point passes height threshold test
   * @param point Point to check (sensor frame)
   * @param sensor_height Height of sensor above ground; <= 0 disables the test
   * @return True if the test is disabled or the point is more than sensor_height / 2 below the sensor
   */
  bool passesHeightThreshold(const Point& point, float sensor_height) const;

  /**
   * @brief Calculate adaptive voxel size based on point cloud extent and target point count
   *
   * Computes an appropriate voxel size to achieve approximately the target number of points
   * after voxelization. The voxel size is calculated based on the XY extent of the point cloud
   * and is clamped to reasonable bounds (0.1m - 2.0m).
   *
   * @param points Input point cloud to analyze
   * @param target_points Desired number of points after downsampling
   * @return float Calculated voxel size in meters, clamped to [0.1, 2.0]
   */
  float calculateAdaptiveVoxelSize(const std::vector<Point>& points, int target_points);

  /**
   * @brief Downsample ground points using voxel-based spatial filtering
   *
   * Performs spatially representative downsampling of ground points by dividing the space
   * into voxels and selecting one representative point per voxel. Points are selected based
   * on their proximity to the voxel center, and voxels with higher point density are
   * prioritized when limiting to max_points.
   *
   * The downsampling strategy ensures:
   * - Uniform spatial distribution of selected points
   * - Preservation of ground surface coverage
   * - Priority to more confident detections (denser voxels)
   *
   * @param input_points Original detected ground points
   * @param input_indices Corresponding range image indices (row, col) for each point
   * @param output_points [out] Downsampled ground points
   * @param output_indices [out] Corresponding indices for downsampled points
   * @param max_points Maximum number of points to retain (0 = no limit)
   *
   * @see config_.ground_voxel_size_ for voxel size configuration (typical: 0.3-0.8m)
   */
  void downsampleGroundPoints(const std::vector<Point>& input_points, const std::vector<Point>& input_indices, std::vector<Point>& output_points, std::vector<Point>& output_indices, int max_points);
};

}  // namespace vineslam_core
