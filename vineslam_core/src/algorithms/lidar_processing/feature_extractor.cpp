#include <vineslam_core/algorithms/lidar_processing/feature_extractor.h>
#include <vineslam_core/utils/constants.h>

#include <algorithm>
#include <cmath>

namespace vineslam_core
{

// ScanLineInfo Implementation
void ScanLineInfo::reset(size_t cloud_size)
{
  start_index_ = 0;
  end_index_ = 0;
  is_ground_.assign(cloud_size, false);
  column_indices_.assign(cloud_size, 0);
  ranges_.assign(cloud_size, 0.0f);
}

// FeatureExtractionResult Implementation
void FeatureExtractionResult::reset()
{
  corner_features_.clear();
  planar_features_.clear();
  corner_count_ = 0;
  planar_count_ = 0;
}

// FeatureExtractor Implementation
FeatureExtractor::FeatureExtractor(const FeatureExtractorConfig& config) : config_(config)
{
}

bool FeatureExtractor::extractFeatures(const std::vector<SegmentedPoint>& segmented_points, const ScanLineInfo& scan_info, FeatureExtractionResult& result)
{
  // Reset results
  result.reset();

  if (segmented_points.empty())
  {
    return false;
  }

  size_t cloud_size = segmented_points.size();

  // Compute smoothness values for all points
  std::vector<PointSmoothness> smoothness_values;
  computePointSmoothness(segmented_points, scan_info, smoothness_values);

  if (smoothness_values.empty())
  {
    return false;
  }

  // Mark occluded points
  std::vector<bool> neighbor_picked(cloud_size, false);
  markOccludedPoints(scan_info, neighbor_picked);

  // Extract features by scan lines and sub-regions
  int corner_id = 0;
  int planar_id = 0;

  // Process each scan line (simplified approach - assumes organized data)
  int points_per_scan = static_cast<int>(cloud_size) / config_.sub_regions_per_scan_;

  for (int scan_idx = 0; scan_idx < config_.sub_regions_per_scan_; scan_idx++)
  {
    int scan_start = scan_idx * points_per_scan;
    int scan_end = std::min((scan_idx + 1) * points_per_scan, static_cast<int>(cloud_size));

    if (scan_end <= scan_start)
      continue;

    // Divide scan line into sub-regions
    for (int region = 0; region < config_.sub_regions_per_scan_; region++)
    {
      int region_start = scan_start + region * (scan_end - scan_start) / config_.sub_regions_per_scan_;
      int region_end = scan_start + (region + 1) * (scan_end - scan_start) / config_.sub_regions_per_scan_;

      if (region_end <= region_start)
        continue;

      // Extract corner features from this region
      extractCornerFeaturesFromRegion(segmented_points, smoothness_values, scan_info, neighbor_picked, region_start, region_end, result.corner_features_, corner_id);

      // Extract planar features from this region
      extractPlanarFeaturesFromRegion(segmented_points, smoothness_values, scan_info, neighbor_picked, region_start, region_end, result.planar_features_, planar_id);
    }
  }

  result.corner_count_ = result.corner_features_.size();
  result.planar_count_ = result.planar_features_.size();

  return result.corner_count_ > 0 || result.planar_count_ > 0;
}

bool FeatureExtractor::createScanLineInfo(const SegmentationResult& segmentation_result, const RangeImage& range_image, ScanLineInfo& scan_info)
{
  if (segmentation_result.segmented_points_.empty())
  {
    return false;
  }

  size_t cloud_size = segmentation_result.segmented_points_.size();
  scan_info.reset(cloud_size);

  // Fill scan line information from segmented points
  for (size_t i = 0; i < cloud_size; ++i)
  {
    const auto& seg_pt = segmentation_result.segmented_points_[i];

    scan_info.is_ground_[i] = seg_pt.is_ground_;
    scan_info.column_indices_[i] = seg_pt.col_index_;
    scan_info.ranges_[i] = seg_pt.range_;
  }

  scan_info.start_index_ = 5;                               // Skip first few points
  scan_info.end_index_ = static_cast<int>(cloud_size) - 5;  // Skip last few points

  return true;
}

void FeatureExtractor::transformFeatures(FeatureExtractionResult& result, const Tf& transform)
{
  // Transform corner features
  for (auto& corner : result.corner_features_)
  {
    corner.pos_ = corner.pos_ * transform;
  }

  // Transform planar features
  for (auto& planar : result.planar_features_)
  {
    planar.pos_ = planar.pos_ * transform;
  }
}

void FeatureExtractor::updateConfig(const FeatureExtractorConfig& config)
{
  config_ = config;
}

void FeatureExtractor::computePointSmoothness(const std::vector<SegmentedPoint>& segmented_points, const ScanLineInfo& scan_info, std::vector<PointSmoothness>& smoothness_values)
{
  size_t cloud_size = segmented_points.size();
  smoothness_values.resize(cloud_size);

  // Skip boundary points
  int neighborhood = config_.occlusion_neighborhood_;

  for (size_t i = neighborhood; i < cloud_size - neighborhood; ++i)
  {
    // Calculate smoothness using range differences
    float smoothness = calculateSmoothness(i, scan_info.ranges_, neighborhood);

    smoothness_values[i] = PointSmoothness(smoothness * smoothness, i);
  }

  // Initialize boundary points with zero smoothness
  for (int i = 0; i < neighborhood; ++i)
  {
    smoothness_values[i] = PointSmoothness(0.0f, i);
    if (cloud_size - 1 - i < cloud_size)
    {
      smoothness_values[cloud_size - 1 - i] = PointSmoothness(0.0f, cloud_size - 1 - i);
    }
  }
}

void FeatureExtractor::markOccludedPoints(const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked)
{
  size_t cloud_size = scan_info.ranges_.size();

  for (size_t i = config_.occlusion_neighborhood_; i < cloud_size - config_.occlusion_neighborhood_ - 1; ++i)
  {
    float depth1 = scan_info.ranges_[i];
    float depth2 = scan_info.ranges_[i + 1];
    int col_diff = std::abs(scan_info.column_indices_[i + 1] - scan_info.column_indices_[i]);

    if (col_diff < config_.max_column_diff_)
    {
      // Check for depth discontinuity
      if (depth1 - depth2 > config_.depth_diff_threshold_)
      {
        // Mark points behind the discontinuity
        for (int j = 0; j < config_.occlusion_neighborhood_; ++j)
        {
          if (i - j < neighbor_picked.size())
          {
            neighbor_picked[i - j] = true;
          }
        }
        neighbor_picked[i] = true;
      }
      else if (depth2 - depth1 > config_.depth_diff_threshold_)
      {
        // Mark points behind the discontinuity
        for (int j = 1; j <= config_.occlusion_neighborhood_; ++j)
        {
          if (i + j < neighbor_picked.size())
          {
            neighbor_picked[i + j] = true;
          }
        }
      }
    }

    // Check for relative depth changes
    float diff1 = std::abs(scan_info.ranges_[i - 1] - scan_info.ranges_[i]);
    float diff2 = std::abs(scan_info.ranges_[i + 1] - scan_info.ranges_[i]);

    if (diff1 > config_.relative_depth_threshold_ * scan_info.ranges_[i] && diff2 > config_.relative_depth_threshold_ * scan_info.ranges_[i])
    {
      neighbor_picked[i] = true;
    }
  }
}

void FeatureExtractor::extractCornerFeaturesFromRegion(const std::vector<SegmentedPoint>& segmented_points, const std::vector<PointSmoothness>& smoothness_values, const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked, int start_idx,
                                                       int end_idx, std::vector<Corner>& corner_features, int& corner_id)
{
  if (start_idx >= end_idx || start_idx < 0 || end_idx > static_cast<int>(smoothness_values.size()))
  {
    return;
  }

  // Create local copy of smoothness values for this region
  std::vector<PointSmoothness> region_smoothness(smoothness_values.begin() + start_idx, smoothness_values.begin() + end_idx);

  // Sort by smoothness (descending for edge features)
  std::sort(region_smoothness.begin(), region_smoothness.end(), [](const PointSmoothness& a, const PointSmoothness& b) { return a.smoothness_value_ > b.smoothness_value_; });

  int features_picked = 0;

  // Extract edge features (highest curvature)
  for (const auto& smoothness : region_smoothness)
  {
    if (features_picked >= config_.edge_features_per_region_)
    {
      break;
    }

    size_t idx = smoothness.point_index_;

    // Check if point should be excluded
    if (neighbor_picked[idx] || scan_info.is_ground_[idx] || shouldExcludePoint(segmented_points[idx], smoothness.smoothness_value_, true))
    {
      continue;
    }

    // Create corner feature
    Corner corner(segmented_points[idx].position_, segmented_points[idx].plane_label_, corner_id++);
    corner_features.push_back(corner);
    features_picked++;

    // Mark neighborhood to prevent clustering
    markNeighborhood(idx, scan_info, neighbor_picked);
  }
}

void FeatureExtractor::extractPlanarFeaturesFromRegion(const std::vector<SegmentedPoint>& segmented_points, const std::vector<PointSmoothness>& smoothness_values, const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked, int start_idx,
                                                       int end_idx, std::vector<Planar>& planar_features, int& planar_id)
{
  if (start_idx >= end_idx || start_idx < 0 || end_idx > static_cast<int>(smoothness_values.size()))
  {
    return;
  }

  // Create local copy of smoothness values for this region
  std::vector<PointSmoothness> region_smoothness(smoothness_values.begin() + start_idx, smoothness_values.begin() + end_idx);

  // Sort by smoothness (ascending for planar features)
  std::sort(region_smoothness.begin(), region_smoothness.end());

  int features_picked = 0;

  // Extract planar features (lowest curvature)
  for (const auto& smoothness : region_smoothness)
  {
    if (features_picked >= config_.planar_features_per_region_)
    {
      break;
    }

    size_t idx = smoothness.point_index_;

    // Check if point should be excluded
    if (neighbor_picked[idx] || shouldExcludePoint(segmented_points[idx], smoothness.smoothness_value_, false))
    {
      continue;
    }

    // Create planar feature
    Planar planar(segmented_points[idx].position_, segmented_points[idx].plane_label_, planar_id++);
    planar_features.push_back(planar);
    features_picked++;

    // Mark neighborhood to prevent clustering
    markNeighborhood(idx, scan_info, neighbor_picked);
  }
}

void FeatureExtractor::markNeighborhood(size_t point_idx, const ScanLineInfo& scan_info, std::vector<bool>& neighbor_picked)
{
  neighbor_picked[point_idx] = true;

  size_t cloud_size = neighbor_picked.size();

  // Mark forward neighbors
  for (int m = 1; m <= config_.occlusion_neighborhood_; m++)
  {
    size_t forward_idx = point_idx + m;
    if (forward_idx >= cloud_size)
      break;

    int col_diff = std::abs(scan_info.column_indices_[forward_idx] - scan_info.column_indices_[forward_idx - 1]);
    if (col_diff > config_.max_column_diff_)
      break;

    neighbor_picked[forward_idx] = true;
  }

  // Mark backward neighbors
  for (int m = -1; m >= -config_.occlusion_neighborhood_; m--)
  {
    int backward_idx = static_cast<int>(point_idx) + m;
    if (backward_idx < 0)
      break;

    int col_diff = std::abs(scan_info.column_indices_[backward_idx] - scan_info.column_indices_[backward_idx + 1]);
    if (col_diff > config_.max_column_diff_)
      break;

    neighbor_picked[backward_idx] = true;
  }
}

bool FeatureExtractor::hasDepthDiscontinuity(float range1, float range2, int col_diff) const
{
  return (col_diff < config_.max_column_diff_) && (std::abs(range1 - range2) > config_.depth_diff_threshold_);
}

bool FeatureExtractor::shouldExcludePoint(const SegmentedPoint& point, float smoothness, bool is_edge_extraction) const
{
  if (is_edge_extraction)
  {
    // For edge features, require high curvature and not ground
    return (smoothness < config_.edge_threshold_) || point.is_ground_;
  }
  else
  {
    // For planar features, require low curvature
    return smoothness > config_.planar_threshold_;
  }
}

float FeatureExtractor::calculateSmoothness(size_t center_idx, const std::vector<float>& ranges, int neighborhood_size) const
{
  if (center_idx < static_cast<size_t>(neighborhood_size) || center_idx >= ranges.size() - neighborhood_size)
  {
    return 0.0f;
  }

  float center_range = ranges[center_idx];
  float neighbor_sum = 0.0f;

  // Sum ranges in neighborhood (excluding center)
  for (int i = -neighborhood_size; i <= neighborhood_size; ++i)
  {
    if (i != 0)
    {
      neighbor_sum += ranges[center_idx + i];
    }
  }

  // Calculate smoothness as range difference
  float smoothness = neighbor_sum - (2 * neighborhood_size) * center_range;

  return smoothness;
}

}  // namespace vineslam_core
