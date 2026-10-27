/**
 * @file plane_segmentor.h
 * @brief Plane segmentation for organized point clouds from omnidirectional LiDAR
 */

#pragma once

#include <vineslam_core/algorithms/lidar_processing/range_projector.h>
#include <vineslam_core/algorithms/lidar_processing/ground_detector.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/vec.h>
#include <vineslam_core/algorithms/filters/ransac.h>
#include <vineslam_core/algorithms/filters/convex_hull.h>
#include <vineslam_core/utils/constants.h>

#include <vector>
#include <deque>
#include <Eigen/Dense>

namespace vineslam_core
{

/**
 * @brief Configuration parameters for plane segmentation
 */
struct PlaneSegmentorConfig
{
  /// @brief Plane segmentation angle threshold (radians)
  float plane_angle_threshold_ = 0.698f;  // ~40 degrees

  /// @brief Minimum points required for valid segment
  int segment_min_point_count_ = 5;

  /// @brief Minimum scan lines required for valid segment
  int segment_min_line_count_ = 3;

  /// @brief Minimum points for large segment (bypasses line count check)
  int large_segment_threshold_ = 30;

  /// @brief Whether to use vertical planes extraction
  bool extract_vertical_planes_ = true;

  /// @brief LeGO-LOAM outlier cloud: points of the rejected segments in image rows >= this one
  /// (above the ground rows), every 5th column; -1 = not collected (v2)
  int outlier_min_row_ = -1;

  /// @brief RANSAC iterations for plane fitting
  int ransac_iterations_ = 128;

  /// @brief RANSAC distance threshold for plane fitting
  float ransac_distance_threshold_ = 0.10f;

  /// @brief Maximum points per plane (prevents dense planes)
  size_t max_points_per_plane_ = 7000;

  /// @brief Minimum points per plane
  size_t min_points_per_plane_ = 10;

  /// @brief Minimum area for valid vertical plane
  float min_plane_area_ = 4.0f;
};

/**
 * @brief Segmented point with plane label information
 */
struct SegmentedPoint
{
  /// @brief 3D position of the point
  Point position_;

  /// @brief Plane label/ID (0 = no plane, >0 = plane ID)
  int plane_label_ = 0;

  /// @brief Whether point belongs to ground
  bool is_ground_ = false;

  /// @brief Original column index in range image
  int col_index_ = 0;

  /// @brief Range value from sensor
  float range_ = 0.0f;

  /**
   * @brief Constructor
   * @param pos Point position
   * @param label Plane label
   */
  SegmentedPoint(const Point& pos, int label) : position_(pos), plane_label_(label)
  {
  }

  /**
   * @brief Default constructor
   */
  SegmentedPoint() = default;
};

/**
 * @brief Organized cloud information for feature extraction (equivalent to SegPCL)
 */
struct SegmentedCloudInfo
{
  /// @brief Start column index for each scan line
  std::vector<int> start_col_idx_;

  /// @brief End column index for each scan line
  std::vector<int> end_col_idx_;

  /// @brief Column index in original range image for each point
  std::vector<int> col_idx_;

  /// @brief Range value for each point
  std::vector<float> range_;

  /// @brief Ground flag for each point
  std::vector<bool> is_ground_;

  /**
   * @brief Reset structure
   * @param vertical_scans Number of vertical scan lines
   * @param cloud_size Expected cloud size
   */
  void reset(int vertical_scans, size_t cloud_size)
  {
    start_col_idx_.assign(vertical_scans, 0);
    end_col_idx_.assign(vertical_scans, 0);
    col_idx_.assign(cloud_size, 0);
    range_.assign(cloud_size, 0.0f);
    is_ground_.assign(cloud_size, false);
  }
};

/**
 * @brief Segmentation results structure
 */
struct SegmentationResult
{
  /// @brief Segmented point cloud
  std::vector<SegmentedPoint> segmented_points_;

  /// @brief Label matrix (same size as range image)
  Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic> label_matrix_;

  /// @brief Extracted vertical planes
  std::vector<SemiPlane> vertical_planes_;

  /// @brief Points of the rejected segments (PlaneSegmentorConfig::outlier_min_row_), LeGO-LOAM's outlier cloud
  std::vector<Point> outlier_points_;

  /// @brief Organized cloud information for feature extraction
  SegmentedCloudInfo cloud_info_;

  /// @brief Number of detected segments
  int segment_count_ = 0;

  /**
   * @brief Reset segmentation results
   * @param rows Number of vertical scan lines
   * @param cols Number of horizontal scan points
   */
  void reset(int rows, int cols);

  /**
   * @brief Get points belonging to specific plane label
   * @param label Plane label to query
   * @return Vector of points with specified label
   */
  std::vector<Point> getPointsWithLabel(int label) const;
};

/**
 * @brief Segments organized point clouds into planar regions
 *
 * Implements region growing algorithm for plane segmentation using
 * range image connectivity and angular thresholds. Also extracts
 * higher-level vertical planes using clustering and RANSAC fitting.
 */
class PlaneSegmentor
{
public:
  /**
   * @brief Constructor
   * @param config Plane segmentation configuration
   */
  explicit PlaneSegmentor(const PlaneSegmentorConfig& config);

  /**
   * @brief Destructor
   */
  ~PlaneSegmentor() = default;

  /**
   * @brief Segment range image into planar regions
   * @param range_image Input range image
   * @param ground_result Ground detection results (for masking)
   * @param result Output segmentation results
   * @return True if segmentation successful
   */
  bool segmentPlanes(const RangeImage& range_image, const GroundDetectionResult& ground_result, SegmentationResult& result);

  /**
   * @brief Extract high-level vertical planes from segmented points
   * @param segmented_points Input segmented point cloud
   * @param ground_plane Reference ground plane
   * @param vertical_planes Output vertical planes
   * @return True if plane extraction successful
   */
  bool extractVerticalPlanes(const std::vector<SegmentedPoint>& segmented_points, const SemiPlane& ground_plane, std::vector<SemiPlane>& vertical_planes);

  /**
   * @brief Apply coordinate transformation to segmentation results
   * @param result Segmentation results to transform
   * @param transform Transformation matrix
   */
  void transformSegmentationResult(SegmentationResult& result, const Tf& transform);

  /**
   * @brief Get current configuration
   * @return Current plane segmentor configuration
   */
  const PlaneSegmentorConfig& getConfig() const
  {
    return config_;
  }

  /**
   * @brief Update configuration parameters
   * @param config New configuration parameters
   */
  void updateConfig(const PlaneSegmentorConfig& config);

  /**
   * @brief Angular spacing of the range image used by the segmentation
   *
   * Defaults to the VLP-16 values (0.2 / 2.0 deg) for every LiDAR type, as in v2; set from the
   * measured ring geometry with lidar.ring_source field / organized / auto.
   */
  void setAngularResolution(float ang_res_x, float ang_res_y)
  {
    ang_res_x_ = ang_res_x;
    ang_res_y_ = ang_res_y;
  }

private:
  /// @brief Plane segmentation configuration
  PlaneSegmentorConfig config_;

  /// @brief Range image angular resolutions (set during segmentation)
  float ang_res_x_ = 0.2f * constants::DEGREE_TO_RAD;  ///< Horizontal spacing between image columns (VLP-16 values by default, as in v2)
  float ang_res_y_ = 2.0f * constants::DEGREE_TO_RAD;  ///< Vertical spacing between image rows

  /**
   * @brief Perform region growing segmentation
   * @param range_image Input range image
   * @param ground_mask Ground point mask
   * @param label_matrix Output label matrix
   * @return Number of valid segments found
   */
  int performRegionGrowing(const RangeImage& range_image, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask, Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& label_matrix);

  /**
   * @brief Label connected components using flood fill
   * @param range_image Input range image
   * @param ground_mask Ground point mask
   * @param label_matrix Label matrix to update
   * @param start_row Starting row for labeling
   * @param start_col Starting column for labeling
   * @param label Current label value
   * @return True if valid segment was labeled
   */
  bool labelConnectedComponent(const RangeImage& range_image, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask, Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& label_matrix, int start_row, int start_col, int label);

  /**
   * @param range_image Input range image containing projected LiDAR data
   * @param label_matrix Plane label matrix from region growing segmentation
   * @param ground_mask Ground point mask from ground detection
   * @param segmented_points Output vector of segmented points with plane labels
   * @param cloud_info Output organized cloud information for feature extraction
   */
  void createSegmentedPointCloud(const RangeImage& range_image, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& label_matrix, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask,
                                 std::vector<SegmentedPoint>& segmented_points, SegmentedCloudInfo& cloud_info, std::vector<Point>& outlier_points);

  /**
   * @brief Cluster non-ground points for vertical plane extraction
   * @param points Input point cloud
   * @param ground_plane Reference ground plane
   * @param clustered_planes Output clustered point sets
   */
  void clusterPointsForPlaneExtraction(const std::vector<Point>& points, const SemiPlane& ground_plane, std::vector<Plane>& clustered_planes);

  /**
   * @brief Fit planes to point clusters using RANSAC
   * @param clustered_planes Input point clusters
   * @param fitted_planes Output RANSAC-fitted planes
   */
  void fitPlanesToClusters(const std::vector<Plane>& clustered_planes, std::vector<Plane>& fitted_planes);

  /**
   * @brief Convert planes to semi-planes with convex hull
   * @param fitted_planes Input fitted planes
   * @param ground_plane Reference ground plane
   * @param vertical_planes Output vertical semi-planes
   */
  void convertToSemiPlanes(const std::vector<Plane>& fitted_planes, const SemiPlane& ground_plane, std::vector<SemiPlane>& vertical_planes);

  /**
   * @brief Check if two points should belong to same segment
   * @param range1 Range of first point
   * @param range2 Range of second point
   * @param is_horizontal True if points are horizontally adjacent
   * @return True if points should be in same segment
   */
  bool shouldBelongToSameSegment(float range1, float range2, bool is_horizontal) const;

  /**
   * @brief Validate segment based on size and distribution
   * @param segment_size Number of points in segment
   * @param line_count Number of scan lines segment spans
   * @return True if segment meets validity criteria
   */
  bool validateSegment(int segment_size, int line_count) const;

  /**
   * @brief Check plane consistency with ground reference
   * @param plane Plane to check
   * @param ground_plane Reference ground plane
   * @return True if plane is consistent (not horizontal)
   */
  bool checkPlaneConsistency(const SemiPlane& plane, const SemiPlane& ground_plane) const;

  /// @brief 4-connected neighborhood offsets (row, col)
  static constexpr std::array<std::pair<int, int>, 4> kNeighborOffsets = { { { 0, -1 }, { -1, 0 }, { 1, 0 }, { 0, 1 } } };
};

}  // namespace vineslam_core
