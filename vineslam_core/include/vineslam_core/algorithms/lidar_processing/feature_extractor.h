/**
 * @file feature_extractor.h
 * @brief Corner and planar feature extraction from segmented LiDAR point clouds
 */

#pragma once

#include <vineslam_core/algorithms/lidar_processing/plane_segmentor.h>
#include <vineslam_core/data_structures/features/feature.h>

#include <vector>
#include <algorithm>

namespace vineslam_core
{

/**
 * @brief Configuration parameters for feature extraction
 */
struct FeatureExtractorConfig
{
  /// @brief Edge feature curvature threshold
  float edge_threshold_ = 0.1f;

  /// @brief Planar feature smoothness threshold
  float planar_threshold_ = 0.1f;

  /// @brief Number of edge features to pick per sub-region
  int edge_features_per_region_ = 2;

  /// @brief Number of planar features to pick per sub-region
  int planar_features_per_region_ = 4;

  /// @brief Number of sub-regions per scan line
  int sub_regions_per_scan_ = 6;

  /// @brief Neighborhood size for occlusion marking
  int occlusion_neighborhood_ = 5;

  /// @brief Column difference threshold for occlusion detection
  int max_column_diff_ = 10;

  /// @brief Depth difference threshold for occlusion (meters)
  float depth_diff_threshold_ = 0.3f;

  /// @brief Relative depth change threshold for occlusion
  float relative_depth_threshold_ = 0.02f;
};

/**
 * @brief Smoothness computation structure for feature extraction
 */
struct PointSmoothness
{
  /// @brief Computed smoothness/curvature value
  float smoothness_value_ = 0.0f;

  /// @brief Original point index in segmented cloud
  size_t point_index_ = 0;

  /**
   * @brief Constructor
   * @param value Smoothness value
   * @param index Point index
   */
  PointSmoothness(float value, size_t index) : smoothness_value_(value), point_index_(index)
  {
  }

  /**
   * @brief Default constructor
   */
  PointSmoothness() = default;

  /**
   * @brief Comparison operator for sorting by smoothness value
   */
  bool operator<(const PointSmoothness& other) const
  {
    return smoothness_value_ < other.smoothness_value_;
  }
};

/**
 * @brief Structure to organize scan line information for feature extraction
 */
struct ScanLineInfo
{
  /// @brief Start index of this scan line in segmented cloud
  int start_index_ = 0;

  /// @brief End index of this scan line in segmented cloud
  int end_index_ = 0;

  /// @brief Whether points are marked as ground
  std::vector<bool> is_ground_;

  /// @brief Column indices in original range image
  std::vector<int> column_indices_;

  /// @brief Range values for each point
  std::vector<float> ranges_;

  /**
   * @brief Reset scan line information
   * @param cloud_size Expected size of point cloud
   */
  void reset(size_t cloud_size);
};

/**
 * @brief Feature extraction results
 */
struct FeatureExtractionResult
{
  /// @brief Extracted corner features
  std::vector<Corner> corner_features_;

  /// @brief Extracted planar features
  std::vector<Planar> planar_features_;

  /// @brief Number of corner features extracted
  size_t corner_count_ = 0;

  /// @brief Number of planar features extracted
  size_t planar_count_ = 0;

  /**
   * @brief Reset extraction results
   */
  void reset();
};

/**
 * @brief Extracts corner and planar features from segmented LiDAR point clouds
 *
 * Implements curvature-based feature extraction algorithm that identifies
 * corner (high curvature) and planar (low curvature) features while handling
 * occlusions and ground points. Features are extracted from organized scan
 * lines with sub-region processing for uniform distribution.
 */
class FeatureExtractor
{
public:
  /**
   * @brief Constructor
   * @param config Feature extraction configuration
   */
  explicit FeatureExtractor(const FeatureExtractorConfig& config);

  /**
   * @brief Destructor
   */
  ~FeatureExtractor() = default;

  /**
   * @brief Extract features from segmented point cloud
   * @param segmented_points Input segmented point cloud
   * @param scan_info Scan line organization information
   * @param result Output feature extraction results
   * @return True if feature extraction successful
   */
  bool extractFeatures(const std::vector<SegmentedPoint>& segmented_points, const ScanLineInfo& scan_info, FeatureExtractionResult& result);

  /**
   * @brief Create scan line information from segmentation result
   * @param segmentation_result Input segmentation result
   * @param range_image Original range image
   * @param scan_info Output scan line information
   * @return True if scan info creation successful
   */
  bool createScanLineInfo(const SegmentationResult& segmentation_result, const RangeImage& range_image, ScanLineInfo& scan_info);

  /**
   * @brief Apply coordinate transformation to extracted features
   * @param result Feature extraction results to transform
   * @param transform Transformation matrix
   */
  void transformFeatures(FeatureExtractionResult& result, const Tf& transform);

  /**
   * @brief Get current configuration
   * @return Current feature extractor configuration
   */
  const FeatureExtractorConfig& getConfig() const
  {
    return config_;
  }

  /**
   * @brief Update configuration parameters
   * @param config New configuration parameters
   */
  void updateConfig(const FeatureExtractorConfig& config);

private:
  /// @brief Feature extraction configuration
  FeatureExtractorConfig config_;

  /**
   * @brief Compute smoothness values for all points
   * @param segmented_points Input segmented point cloud
   * @param scan_info Scan line information
   * @param smoothness_values Output smoothness values
   */
  void computePointSmoothness(const std::vector<SegmentedPoint>& segmented_points, const ScanLineInfo& scan_info, std::vector<PointSmoothness>& smoothness_values);

  /**
   * @brief Mark occluded points that should not be features
   * @param scan_info Scan line information
   * @param neighbor_picked Output array marking points to skip
   */
  void markOccludedPoints(const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked);

  /**
   * @brief Extract corner features from scan line sub-region
   * @param segmented_points Input segmented point cloud
   * @param smoothness_values Computed smoothness values
   * @param scan_info Scan line information
   * @param neighbor_picked Points to skip
   * @param start_idx Sub-region start index
   * @param end_idx Sub-region end index
   * @param corner_features Output corner features
   * @param corner_id Running corner ID counter
   */
  void extractCornerFeaturesFromRegion(const std::vector<SegmentedPoint>& segmented_points, const std::vector<PointSmoothness>& smoothness_values, const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked, int start_idx, int end_idx,
                                       std::vector<Corner>& corner_features, int& corner_id);

  /**
   * @brief Extract planar features from scan line sub-region
   * @param segmented_points Input segmented point cloud
   * @param smoothness_values Computed smoothness values
   * @param scan_info Scan line information
   * @param neighbor_picked Points to skip
   * @param start_idx Sub-region start index
   * @param end_idx Sub-region end index
   * @param planar_features Output planar features
   * @param planar_id Running planar ID counter
   */
  void extractPlanarFeaturesFromRegion(const std::vector<SegmentedPoint>& segmented_points, const std::vector<PointSmoothness>& smoothness_values, const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked, int start_idx, int end_idx,
                                       std::vector<Planar>& planar_features, int& planar_id);

  /**
   * @brief Mark neighboring points to prevent clustering
   * @param point_idx Center point index
   * @param scan_info Scan line information
   * @param neighbor_picked Output marking array
   */
  void markNeighborhood(size_t point_idx, const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked);

  /**
   * @brief Check for depth discontinuity between adjacent points
   * @param range1 Range of first point
   * @param range2 Range of second point
   * @param col_diff Column difference between points
   * @return True if significant depth discontinuity detected
   */
  bool hasDepthDiscontinuity(float range1, float range2, int col_diff) const;

  /**
   * @brief Check if point should be excluded from feature extraction
   * @param point Segmented point to check
   * @param smoothness Computed smoothness value
   * @param is_edge_extraction True if extracting edge features
   * @return True if point should be excluded
   */
  bool shouldExcludePoint(const SegmentedPoint& point, float smoothness, bool is_edge_extraction) const;

  /**
   * @brief Calculate smoothness using neighborhood range differences
   * @param center_idx Center point index
   * @param ranges Range values array
   * @param neighborhood_size Size of neighborhood to consider
   * @return Computed smoothness value
   */
  float calculateSmoothness(size_t center_idx, const std::vector<float>& ranges, int neighborhood_size) const;
};

}  // namespace vineslam_core
