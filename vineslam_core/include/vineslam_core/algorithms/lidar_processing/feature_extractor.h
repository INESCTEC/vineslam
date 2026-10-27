/**
 * @file feature_extractor.h
 * @brief Corner and planar feature extraction from segmented LiDAR point clouds
 */

#pragma once

#include <vineslam_core/algorithms/lidar_processing/plane_segmentor.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/utils/constants.h>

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

  /// @brief LeGO-LOAM "less sharp" edges per sub-region, including the sharp ones (0 = none, v2;
  /// LeGO-LOAM: 20). They are also marked as corners: their neighbourhoods are not picked as
  /// planars and they are not less flat, as in LeGO-LOAM
  int less_sharp_per_region_ = 0;

  /// @brief Also output LeGO-LOAM's less flat (ground included) in FeatureExtractionResult::lego_less_flat_,
  /// and leave the ground points out of planar_less_flat_ (the filter has its own ground points)
  bool lego_less_flat_ = false;

  /// @brief Number of planar features to pick per sub-region
  int planar_features_per_region_ = 6;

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
 * @brief Structure to organize scan line information for feature extraction (deprecated)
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
 * @brief Feature extraction results with three types of features
 */
struct FeatureExtractionResult
{
  /// @brief Extracted corner features (high curvature)
  std::vector<Corner> corner_features_;

  /// @brief Extracted planar features (explicitly marked as planar)
  std::vector<Planar> planar_features_;

  /// @brief Extracted "less flat" features (neither corner nor explicitly planar)
  std::vector<Planar> planar_less_flat_;

  /// @brief LeGO-LOAM "less sharp" edges (FeatureExtractorConfig::less_sharp_per_region_), including the corner features
  std::vector<Corner> corner_less_sharp_;

  /// @brief LeGO-LOAM "less flat": every point that is not an edge, ground included (FeatureExtractorConfig::lego_less_flat_)
  std::vector<Planar> lego_less_flat_;

  /// @brief Number of corner features extracted
  size_t corner_count_ = 0;

  /// @brief Number of planar features extracted
  size_t planar_count_ = 0;

  /// @brief Number of less flat features extracted
  size_t planar_less_flat_count_ = 0;

  /**
   * @brief Reset extraction results
   */
  void reset();

  /**
   * @brief Get total number of features
   * @return Total feature count
   */
  size_t getTotalFeatureCount() const
  {
    return corner_count_ + planar_count_ + planar_less_flat_count_;
  }
};

/**
 * @brief Extracts corner and planar features from segmented LiDAR point clouds
 *
 * Implements curvature-based feature extraction algorithm that identifies
 * corner (high curvature) and planar (low curvature) features while handling
 * occlusions and ground points. Features are extracted from organized scan
 * lines with sub-region processing for uniform distribution.
 *
 * Three types of features are extracted:
 * 1. Corner features: Points with high curvature (edges)
 * 2. Planar features: Points explicitly marked as planar (not used in final output)
 * 3. Less flat features: Remaining points that are neither corners nor explicitly planar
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
   * @brief Extract features from organized segmented point cloud (main method)
   * @param segmented_points Input segmented point cloud
   * @param cloud_info Organized cloud information structure
   * @param result Output feature extraction results
   * @return True if feature extraction successful
   */
  bool extractFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, FeatureExtractionResult& result);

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
   * @param cloud_info Organized cloud information
   * @param cloud_smoothness Output smoothness values
   */
  void computeSmoothness(const SegmentedCloudInfo& cloud_info, std::vector<PointSmoothness>& cloud_smoothness);

  /**
   * @brief Mark occluded points that should not be features
   * @param cloud_info Organized cloud information
   * @param neighbor_picked Output array marking points to skip
   */
  void markOccludedPoints(const SegmentedCloudInfo& cloud_info, std::vector<int>& neighbor_picked);

  /**
   * @brief Extract features from all scan lines and regions
   * @param segmented_points Input segmented point cloud
   * @param cloud_info Organized cloud information
   * @param cloud_smoothness Computed smoothness values
   * @param neighbor_picked Points to skip
   * @param cloudPlanarLabel Planar point labels
   * @param cloudCornerLabel Corner point labels
   * @param result Output feature extraction results
   */
  void extractFeaturesFromScanLines(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, std::vector<PointSmoothness>& cloud_smoothness, std::vector<int>& neighbor_picked, std::vector<int>& cloudPlanarLabel,
                                    std::vector<int>& cloudCornerLabel, FeatureExtractionResult& result);

  /**
   * @brief Extract edge features from sub-region
   * @param segmented_points Input segmented point cloud
   * @param cloud_info Organized cloud information
   * @param cloud_smoothness Computed smoothness values
   * @param neighbor_picked Points to skip
   * @param cloudCornerLabel Corner point labels
   * @param sp Start index of sub-region
   * @param ep End index of sub-region
   * @param corner_features Output corner features
   * @param corner_id Running corner ID counter
   */
  void extractEdgeFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, const std::vector<PointSmoothness>& cloud_smoothness, std::vector<int>& neighbor_picked, std::vector<int>& cloudCornerLabel, int sp,
                           int ep, std::vector<Corner>& corner_features, std::vector<Corner>& less_sharp, int& corner_id);

  /**
   * @brief Mark planar features and add them to result
   * @param segmented_points Input segmented point cloud
   * @param cloud_info Organized cloud information
   * @param cloud_smoothness Computed smoothness values
   * @param neighbor_picked Points to skip
   * @param cloudPlanarLabel Planar point labels
   * @param sp Start index of sub-region
   * @param ep End index of sub-region
   * @param planar_features Output planar features
   * @param planar_id Running planar ID counter
   */
  void markPlanarFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, const std::vector<PointSmoothness>& cloud_smoothness, std::vector<int>& neighbor_picked, std::vector<int>& cloudPlanarLabel, int sp,
                          int ep, std::vector<Planar>& planar_features, int& planar_id);

  /**
   * @brief Extract "less flat" features from scan line
   * @param segmented_points Input segmented point cloud
   * @param cloud_info Organized cloud information
   * @param cloudPlanarLabel Planar point labels
   * @param cloudCornerLabel Corner point labels
   * @param planar_points_less_flat Output less flat features
   * @param planar_id Running planar ID counter
   * @param scan_line Current scan line index
   */
  void extractLessFlatFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, const std::vector<int>& cloudPlanarLabel, const std::vector<int>& cloudCornerLabel,
                               std::vector<Planar>& planar_points_less_flat, int& planar_id, int scan_line);

  /**
   * @brief Mark neighboring points to prevent clustering
   * @param point_idx Center point index
   * @param cloud_info Organized cloud information
   * @param neighbor_picked Output marking array
   */
  void markNeighborhood(size_t point_idx, const SegmentedCloudInfo& cloud_info, std::vector<int>& neighbor_picked);
};

}  // namespace vineslam_core
