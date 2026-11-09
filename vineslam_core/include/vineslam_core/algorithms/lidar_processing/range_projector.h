/**
 * @file range_projector.h
 * @brief Range image projection for omnidirectional LiDAR sensors
 */

#pragma once

#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/tf.h>
#include <vineslam_core/utils/constants.h>

#include <memory>
#include <vector>
#include <Eigen/Dense>

namespace vineslam_core
{

/**
 * @brief Configuration parameters for LiDAR range projection
 */
struct RangeProjectorConfig
{
  /// @brief Number of vertical scan lines
  int vertical_scans_ = 16;

  /// @brief Number of horizontal scan points
  int horizontal_scans_ = 1800;

  /// @brief Vertical angle at bottom of sensor (radians)
  float vertical_angle_bottom_ = 0.0f;

  /// @brief Angular resolution in horizontal direction (radians)
  float ang_res_x_ = 0.0f;

  /// @brief Angular resolution in vertical direction (radians)
  float ang_res_y_ = 0.0f;

  /// @brief Maximum valid range (meters)
  float max_range_ = 50.0f;

  /// @brief Robot dimension in X for filtering nearby points
  float robot_dim_x_ = 0.5f;

  /// @brief Robot dimension in Y for filtering nearby points
  float robot_dim_y_ = 0.5f;

  /// @brief Image row of each laser ring (RingGeometry::ring_to_row_). Empty: row from the point
  /// elevation with vertical_angle_bottom_ / ang_res_y_ (v2); otherwise the rings given to
  /// projectToRangeImage() are used
  std::vector<int> ring_to_row_;
};

/**
 * @brief Range image structure for organized point cloud representation
 */
struct RangeImage
{
  /// @brief Range matrix (vertical_scans x horizontal_scans)
  Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic> range_mat_;

  /// @brief Organized point cloud array
  std::vector<Point> points_;

  /// @brief Number of valid points in the range image
  size_t valid_points_count_ = 0;

  /**
   * @brief Constructor
   * @param vertical_scans Number of vertical scan lines
   * @param horizontal_scans Number of horizontal scan points
   */
  RangeImage(int vertical_scans, int horizontal_scans);

  /**
   * @brief Reset range image for new scan
   */
  void reset();

  /**
   * @brief Check if point at (row, col) is valid
   * @param row Vertical scan line index
   * @param col Horizontal scan point index
   * @return True if point is valid (range > 0)
   */
  bool isValid(int row, int col) const;

  /**
   * @brief Get point at specific range image coordinates
   * @param row Vertical scan line index
   * @param col Horizontal scan point index
   * @return Point at (row, col)
   */
  const Point& getPoint(int row, int col) const;
};

/**
 * @brief Projects 3D point clouds to range images for organized processing
 *
 * Converts unorganized 3D point clouds from omnidirectional LiDAR sensors
 * into organized range images, enabling efficient neighborhood operations
 * and feature extraction algorithms.
 */
class RangeProjector
{
public:
  /**
   * @brief Constructor
   * @param config Range projection configuration parameters
   */
  explicit RangeProjector(const RangeProjectorConfig& config);

  /**
   * @brief Destructor
   */
  ~RangeProjector() = default;

  /**
   * @brief Project point cloud to range image
   * @param input_cloud Input 3D point cloud
   * @param range_image Output range image structure
   * @return True if projection successful
   */
  bool projectToRangeImage(const std::vector<Point>& input_cloud, RangeImage& range_image);

  /**
   * @brief Apply coordinate transformation during projection
   * @param input_cloud Input 3D point cloud
   * @param transform Transformation to apply
   * @param range_image Output range image structure
   * @return True if projection successful
   */
  bool projectToRangeImage(const std::vector<Point>& input_cloud, const Tf& transform, RangeImage& range_image);

  /**
   * @brief Project with the ring of every point (lidar.ring_source field / organized)
   * @param rings Ring of each point (same size as input_cloud); rows from config ring_to_row_
   */
  bool projectToRangeImage(const std::vector<Point>& input_cloud, const std::vector<int>& rings, RangeImage& range_image);

  /**
   * @brief Get current configuration
   * @return Current range projector configuration
   */
  const RangeProjectorConfig& getConfig() const
  {
    return config_;
  }

  /**
   * @brief Update configuration parameters
   * @param config New configuration parameters
   */
  void updateConfig(const RangeProjectorConfig& config);

private:
  /// @brief Range projection configuration
  RangeProjectorConfig config_;

  /** @brief Projection; rows from the rings when given (and ring_to_row_ set), else from the elevation */
  bool project(const std::vector<Point>& input_cloud, const Tf& transform, const std::vector<int>* rings, RangeImage& range_image);

  /** @brief Column of a point from its azimuth */
  bool columnOf(const Point& point, int& col) const;

  /**
   * @brief Convert 3D point to range image coordinates
   * @param point Input 3D point
   * @param row Output vertical scan line index
   * @param col Output horizontal scan point index
   * @return True if point maps to valid range image coordinates
   */
  bool pointToRangeImageCoords(const Point& point, int& row, int& col) const;

  /**
   * @brief Check if point should be filtered out
   * @param point Input 3D point
   * @param range Point range from sensor
   * @return True if point should be filtered
   */
  bool shouldFilterPoint(const Point& point, float range) const;
};

/**
 * @brief Factory function to create range projector for specific LiDAR types
 * @param lidar_type LiDAR sensor type ("Velodyne", "Robosense", "Ouster")
 * @return Configured range projector
 * @throws std::invalid_argument if unknown LiDAR type
 */
std::unique_ptr<RangeProjector> createRangeProjectorForLidar(const std::string& lidar_type);

}  // namespace vineslam_core
