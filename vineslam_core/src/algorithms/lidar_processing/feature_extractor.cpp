#include <vineslam_core/algorithms/lidar_processing/feature_extractor.h>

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
  planar_less_flat_.clear();
  corner_less_sharp_.clear();
  lego_less_flat_.clear();
  corner_count_ = 0;
  planar_count_ = 0;
  planar_less_flat_count_ = 0;
}

// FeatureExtractor Implementation
FeatureExtractor::FeatureExtractor(const FeatureExtractorConfig& config) : config_(config)
{
}

bool FeatureExtractor::extractFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, FeatureExtractionResult& result)
{
  // Reset results
  result.reset();

  if (segmented_points.empty() || cloud_info.range_.empty())
  {
    std::cout << "[WARN] extractFeatures() failed (" << segmented_points.empty() << "," << cloud_info.range_.empty() << ")\n" << std::flush;
    return false;
  }

  size_t cloud_size = segmented_points.size();
  int vertical_scans = static_cast<int>(cloud_info.start_col_idx_.size());

  // Initialize data structures (exactly like original)
  std::vector<int> cloudPlanarLabel(vertical_scans * 1800, 0);
  std::vector<int> cloudCornerLabel(vertical_scans * 1800, 0);
  std::vector<PointSmoothness> cloud_smoothness(vertical_scans * 1800);
  std::vector<int> neighbor_picked(vertical_scans * 1800, 0);

  // Step 1: Compute smoothness for all points
  computeSmoothness(cloud_info, cloud_smoothness);

  // Step 2: Mark occluded points
  markOccludedPoints(cloud_info, neighbor_picked);

  // Step 3: Extract features by scan lines and regions
  extractFeaturesFromScanLines(segmented_points, cloud_info, cloud_smoothness, neighbor_picked, cloudPlanarLabel, cloudCornerLabel, result);

  // Update final counts
  result.corner_count_ = result.corner_features_.size();
  result.planar_count_ = result.planar_features_.size();
  result.planar_less_flat_count_ = result.planar_less_flat_.size();

  if (result.getTotalFeatureCount() <= 0)
  {
    std::cout << "[WARN] result.getTotalFeatureCount() " << result.getTotalFeatureCount() << "\n" << std::flush;
  }

  return result.getTotalFeatureCount() > 0;
}

void FeatureExtractor::computeSmoothness(const SegmentedCloudInfo& cloud_info, std::vector<PointSmoothness>& cloud_smoothness)
{
  size_t cloud_size = cloud_info.range_.size();

  for (size_t i = 5; i < cloud_size - 5; i++)
  {
    // Compute smoothness exactly like original
    float diff_range = cloud_info.range_[i - 5] + cloud_info.range_[i - 4] + cloud_info.range_[i - 3] + cloud_info.range_[i - 2] + cloud_info.range_[i - 1] + cloud_info.range_[i + 1] + cloud_info.range_[i + 2] + cloud_info.range_[i + 3] +
                       cloud_info.range_[i + 4] + cloud_info.range_[i + 5] - 10 * cloud_info.range_[i];

    cloud_smoothness[i].smoothness_value_ = diff_range * diff_range;
    cloud_smoothness[i].point_index_ = i;
  }
}

void FeatureExtractor::markOccludedPoints(const SegmentedCloudInfo& cloud_info, std::vector<int>& neighbor_picked)
{
  size_t cloud_size = cloud_info.range_.size();

  for (size_t i = 5; i < cloud_size - 6; ++i)
  {
    float depth1 = cloud_info.range_[i];
    float depth2 = cloud_info.range_[i + 1];
    int col_diff = std::abs(cloud_info.col_idx_[i + 1] - cloud_info.col_idx_[i]);

    if (col_diff < 10)
    {
      if (depth1 - depth2 > 0.3f)
      {
        neighbor_picked[i - 5] = 1;
        neighbor_picked[i - 4] = 1;
        neighbor_picked[i - 3] = 1;
        neighbor_picked[i - 2] = 1;
        neighbor_picked[i - 1] = 1;
        neighbor_picked[i] = 1;
      }
      else if (depth2 - depth1 > 0.3f)
      {
        neighbor_picked[i + 1] = 1;
        neighbor_picked[i + 2] = 1;
        neighbor_picked[i + 3] = 1;
        neighbor_picked[i + 4] = 1;
        neighbor_picked[i + 5] = 1;
        neighbor_picked[i + 6] = 1;
      }
    }

    float diff1 = std::abs(cloud_info.range_[i - 1] - cloud_info.range_[i]);
    float diff2 = std::abs(cloud_info.range_[i + 1] - cloud_info.range_[i]);

    if (diff1 > 0.02f * cloud_info.range_[i] && diff2 > 0.02f * cloud_info.range_[i])
    {
      neighbor_picked[i] = 1;
    }
  }
}

void FeatureExtractor::extractFeaturesFromScanLines(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, std::vector<PointSmoothness>& cloud_smoothness, std::vector<int>& neighbor_picked,
                                                    std::vector<int>& cloudPlanarLabel, std::vector<int>& cloudCornerLabel, FeatureExtractionResult& result)
{
  int vertical_scans = static_cast<int>(cloud_info.start_col_idx_.size());
  int corner_id = 0;
  int planar_id = 0;
  int less_flat_id = 0;

  for (int i = 0; i < vertical_scans; i++)
  {
    std::vector<Planar> planar_points_less_flat;

    // Process 6 sub-regions per scan line
    for (int k = 0; k < 6; k++)
    {
      // Compute start and end indexes of the sub-region (exactly like original)
      int sp = (cloud_info.start_col_idx_[i] * (6 - k) + (cloud_info.end_col_idx_[i] * k)) / 6;
      int ep = (cloud_info.start_col_idx_[i] * (5 - k) + (cloud_info.end_col_idx_[i] * (k + 1))) / 6 - 1;

      if (sp >= ep)
        continue;

      // Sort smoothness values for the current sub-region
      std::sort(cloud_smoothness.begin() + sp, cloud_smoothness.begin() + ep + 1, [](const PointSmoothness& a, const PointSmoothness& b) { return a.smoothness_value_ < b.smoothness_value_; });

      // Extract edge features (highest smoothness)
      extractEdgeFeatures(segmented_points, cloud_info, cloud_smoothness, neighbor_picked, cloudCornerLabel, sp, ep, result.corner_features_, result.corner_less_sharp_, corner_id);

      // Extract and mark planar features (add to explicit planar features)
      markPlanarFeatures(segmented_points, cloud_info, cloud_smoothness, neighbor_picked, cloudPlanarLabel, sp, ep, result.planar_features_, planar_id);

      // Extract "less flat" features from this sub-region
      for (int l = sp; l <= ep; l++)
      {
        if (cloudPlanarLabel[l] <= 0 && cloudCornerLabel[l] >= 0)
        {
          Planar planar(segmented_points[l].position_, segmented_points[l].plane_label_, less_flat_id);
          if (config_.lego_less_flat_)
          {
            result.lego_less_flat_.push_back(planar);
          }
          if (!config_.lego_less_flat_ || !cloud_info.is_ground_[l])
          {
            planar_points_less_flat.push_back(planar);
          }
          less_flat_id++;
        }
      }
    }

    // Add less flat features from this scan line to final result
    result.planar_less_flat_.insert(result.planar_less_flat_.end(), planar_points_less_flat.begin(), planar_points_less_flat.end());
  }
}

void FeatureExtractor::extractEdgeFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, const std::vector<PointSmoothness>& cloud_smoothness, std::vector<int>& neighbor_picked,
                                           std::vector<int>& cloudCornerLabel, int sp, int ep, std::vector<Corner>& corner_features, std::vector<Corner>& less_sharp, int& corner_id)
{
  int picked_counter = 0;
  // LeGO-LOAM: the first edges are sharp (and less sharp), the next ones up to the limit less sharp only
  const int limit = std::max(config_.edge_features_per_region_, config_.less_sharp_per_region_);

  // Extract from highest smoothness (end of sorted array)
  for (int l = ep; l >= sp; l--)
  {
    size_t idx = cloud_smoothness[l].point_index_;

    // Check if valid edge feature
    if (neighbor_picked[idx] == 0 && cloud_smoothness[l].smoothness_value_ > config_.edge_threshold_ && !cloud_info.is_ground_[idx])
    {
      picked_counter++;
      if (picked_counter > limit)
      {
        break;
      }
      Corner corner(segmented_points[idx].position_, segmented_points[idx].plane_label_, corner_id);
      if (picked_counter <= config_.edge_features_per_region_)
      {
        corner_features.push_back(corner);
        corner_id++;
      }
      if (picked_counter <= config_.less_sharp_per_region_)
      {
        less_sharp.push_back(corner);
      }

      cloudCornerLabel[idx] = -1;
      markNeighborhood(idx, cloud_info, neighbor_picked);
    }
  }
}

void FeatureExtractor::markPlanarFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, const std::vector<PointSmoothness>& cloud_smoothness, std::vector<int>& neighbor_picked,
                                          std::vector<int>& cloudPlanarLabel, int sp, int ep, std::vector<Planar>& planar_features, int& planar_id)
{
  int picked_counter = 0;

  // Extract from lowest smoothness (start of sorted array)
  for (int l = sp; l <= ep; l++)
  {
    size_t idx = cloud_smoothness[l].point_index_;

    // Check if valid planar feature
    if (neighbor_picked[idx] == 0 && cloud_smoothness[l].smoothness_value_ < config_.planar_threshold_)
    {
      cloudPlanarLabel[idx] = -1;

      // Add to explicit planar features list
      Planar planar(segmented_points[idx].position_, segmented_points[idx].plane_label_, planar_id);
      planar_features.push_back(planar);
      planar_id++;

      picked_counter++;

      if (picked_counter >= config_.planar_features_per_region_)
        break;

      markNeighborhood(idx, cloud_info, neighbor_picked);
    }
  }
}

void FeatureExtractor::extractLessFlatFeatures(const std::vector<SegmentedPoint>& segmented_points, const SegmentedCloudInfo& cloud_info, const std::vector<int>& cloudPlanarLabel, const std::vector<int>& cloudCornerLabel,
                                               std::vector<Planar>& planar_points_less_flat, int& planar_id, int scan_line)
{
  int start_idx = cloud_info.start_col_idx_[scan_line];
  int end_idx = cloud_info.end_col_idx_[scan_line];

  for (int l = start_idx; l <= end_idx; l++)
  {
    // Include points that are neither corner nor planar
    if (cloudPlanarLabel[l] <= 0 && cloudCornerLabel[l] >= 0)
    {
      Planar planar(segmented_points[l].position_, segmented_points[l].plane_label_, planar_id);
      planar_points_less_flat.push_back(planar);
      planar_id++;
    }
  }
}

void FeatureExtractor::markNeighborhood(size_t point_idx, const SegmentedCloudInfo& cloud_info, std::vector<int>& neighbor_picked)
{
  neighbor_picked[point_idx] = 1;

  // Mark forward neighbors
  for (int m = 1; m <= 5; m++)
  {
    if (static_cast<int>(point_idx) + m >= static_cast<int>(cloud_info.col_idx_.size()))
      break;
    int col_diff = std::abs(cloud_info.col_idx_[point_idx + m] - cloud_info.col_idx_[point_idx + m - 1]);
    if (col_diff > 10)
      break;
    else
      neighbor_picked[point_idx + m] = 1;
  }

  // Mark backward neighbors
  for (int m = -1; m >= -5; m--)
  {
    if (static_cast<int>(point_idx) + m < 0)
      break;
    int col_diff = std::abs(cloud_info.col_idx_[point_idx + m] - cloud_info.col_idx_[point_idx + m + 1]);
    if (col_diff > 10)
      break;
    else
      neighbor_picked[point_idx + m] = 1;
  }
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

  // Transform less flat features
  for (auto& planar : result.planar_less_flat_)
  {
    planar.pos_ = planar.pos_ * transform;
  }

  for (auto& corner : result.corner_less_sharp_)
  {
    corner.pos_ = corner.pos_ * transform;
  }

  for (auto& planar : result.lego_less_flat_)
  {
    planar.pos_ = planar.pos_ * transform;
  }
}

void FeatureExtractor::updateConfig(const FeatureExtractorConfig& config)
{
  config_ = config;
}

}  // namespace vineslam_core
