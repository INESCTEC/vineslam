#include <vineslam_core/algorithms/lidar_processing/plane_segmentor.h>

#include <deque>
#include <array>
#include <algorithm>
#include <cmath>

namespace vineslam_core
{

// SegmentationResult Implementation
void SegmentationResult::reset(int rows, int cols)
{
  segmented_points_.clear();
  label_matrix_.resize(rows, cols);
  label_matrix_.setZero();
  vertical_planes_.clear();
  outlier_points_.clear();
  segment_count_ = 0;
}

std::vector<Point> SegmentationResult::getPointsWithLabel(int label) const
{
  std::vector<Point> points;
  for (const auto& seg_pt : segmented_points_)
  {
    if (seg_pt.plane_label_ == label)
    {
      points.push_back(seg_pt.position_);
    }
  }
  return points;
}

// PlaneSegmentor Implementation
PlaneSegmentor::PlaneSegmentor(const PlaneSegmentorConfig& config) : config_(config)
{
}

bool PlaneSegmentor::segmentPlanes(const RangeImage& range_image, const GroundDetectionResult& ground_result, SegmentationResult& result)
{
  // Reset results
  result.reset(range_image.range_mat_.rows(), range_image.range_mat_.cols());

  // Perform region growing segmentation
  int segment_count = performRegionGrowing(range_image, ground_result.ground_mask_, result.label_matrix_);

  if (segment_count == 0)
  {
    return false;
  }

  // Create segmented point cloud
  createSegmentedPointCloud(range_image, result.label_matrix_, ground_result.ground_mask_, result.segmented_points_, result.cloud_info_, result.outlier_points_);

  result.segment_count_ = segment_count;

  // Extract vertical planes if enabled
  if (config_.extract_vertical_planes_)
  {
    extractVerticalPlanes(result.segmented_points_, ground_result.ground_plane_, result.vertical_planes_);
  }

  return true;
}

bool PlaneSegmentor::extractVerticalPlanes(const std::vector<SegmentedPoint>& segmented_points, const SemiPlane& ground_plane, std::vector<SemiPlane>& vertical_planes)
{
  // Collect non-ground points
  std::vector<Point> non_ground_points;
  for (const auto& seg_pt : segmented_points)
  {
    if (!seg_pt.is_ground_ && seg_pt.position_ != Point(0, 0, 0))
    {
      // Check distance from ground plane
      if (ground_plane.point2Plane(seg_pt.position_) > 0.2f)
      {
        non_ground_points.push_back(seg_pt.position_);
      }
    }
  }

  if (non_ground_points.empty())
  {
    return false;
  }

  // Cluster points for plane extraction
  std::vector<Plane> clustered_planes;
  clusterPointsForPlaneExtraction(non_ground_points, ground_plane, clustered_planes);

  // Fit planes using RANSAC
  std::vector<Plane> fitted_planes;
  fitPlanesToClusters(clustered_planes, fitted_planes);

  // Convert to semi-planes
  convertToSemiPlanes(fitted_planes, ground_plane, vertical_planes);

  return !vertical_planes.empty();
}

void PlaneSegmentor::transformSegmentationResult(SegmentationResult& result, const Tf& transform)
{
  // Transform segmented points
  for (auto& seg_pt : result.segmented_points_)
  {
    seg_pt.position_ = seg_pt.position_ * transform;
  }

  for (auto& pt : result.outlier_points_)
  {
    pt = pt * transform;
  }

  // Transform vertical planes
  for (auto& plane : result.vertical_planes_)
  {
    for (auto& pt : plane.points_)
    {
      pt = pt * transform;
    }
    for (auto& pt : plane.extremas_)
    {
      pt = pt * transform;
    }
    plane.centroid_ = plane.centroid_ * transform;
  }
}

void PlaneSegmentor::updateConfig(const PlaneSegmentorConfig& config)
{
  config_ = config;
}

int PlaneSegmentor::performRegionGrowing(const RangeImage& range_image, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask, Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& label_matrix)
{
  int rows = range_image.range_mat_.rows();
  int cols = range_image.range_mat_.cols();
  int current_label = 1;

  for (int i = 0; i < rows; i++)
  {
    for (int j = 0; j < cols; j++)
    {
      // Skip if already labeled or is ground
      if (label_matrix(i, j) != 0 || ground_mask(i, j) == 1)
      {
        continue;
      }

      // Skip invalid points
      if (!range_image.isValid(i, j))
      {
        continue;
      }

      // Try to label this connected component
      if (labelConnectedComponent(range_image, ground_mask, label_matrix, i, j, current_label))
      {
        current_label++;
      }
    }
  }

  return current_label - 1;  // Number of valid segments
}

bool PlaneSegmentor::labelConnectedComponent(const RangeImage& range_image, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask, Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& label_matrix, int start_row, int start_col,
                                             int label)
{
  using Coord2D = std::pair<int, int>;

  std::deque<Coord2D> queue;
  std::deque<Coord2D> global_queue;

  queue.emplace_back(start_row, start_col);
  global_queue.emplace_back(start_row, start_col);

  std::vector<bool> line_count_flag(range_image.range_mat_.rows(), false);

  int rows = range_image.range_mat_.rows();
  int cols = range_image.range_mat_.cols();

  while (!queue.empty())
  {
    Coord2D from_coord = queue.front();
    queue.pop_front();

    int from_row = from_coord.first;
    int from_col = from_coord.second;

    // Mark current point
    label_matrix(from_row, from_col) = label;

    float d1 = range_image.range_mat_(from_row, from_col);

    // Check all neighbors
    for (const auto& offset : kNeighborOffsets)
    {
      int new_row = from_row + offset.first;
      int new_col = from_col + offset.second;

      // Handle boundary conditions
      if (new_row < 0 || new_row >= rows)
        continue;
      if (new_col < 0)
        new_col = cols - 1;
      if (new_col >= cols)
        new_col = 0;

      // Skip if already labeled or invalid
      if (label_matrix(new_row, new_col) != 0)
        continue;
      if (!range_image.isValid(new_row, new_col))
        continue;
      if (ground_mask(new_row, new_col) == 1)
        continue;

      float d2 = range_image.range_mat_(new_row, new_col);

      // Check if points should belong to same segment
      bool is_horizontal = (offset.first == 0);
      if (shouldBelongToSameSegment(d1, d2, is_horizontal))
      {
        queue.emplace_back(new_row, new_col);
        global_queue.emplace_back(new_row, new_col);
        label_matrix(new_row, new_col) = label;
        line_count_flag[new_row] = true;
      }
    }
  }

  // Validate segment
  int line_count = std::count(line_count_flag.begin(), line_count_flag.end(), true);
  bool is_valid = validateSegment(static_cast<int>(global_queue.size()), line_count);

  if (!is_valid)
  {
    // Mark as invalid segment
    for (const auto& coord : global_queue)
    {
      label_matrix(coord.first, coord.second) = 999999;
    }
    return false;
  }

  return true;
}

void PlaneSegmentor::createSegmentedPointCloud(const RangeImage& range_image, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& label_matrix, const Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask,
                                               std::vector<SegmentedPoint>& segmented_points, SegmentedCloudInfo& cloud_info, std::vector<Point>& outlier_points)
{
  outlier_points.clear();
  int vertical_scans = range_image.range_mat_.rows();
  int horizontal_scans = range_image.range_mat_.cols();

  // Reset outputs
  segmented_points.clear();
  size_t estimated_size = vertical_scans * horizontal_scans;
  cloud_info.reset(vertical_scans, estimated_size);

  int seg_cloud_size = 0;

  // Process each vertical scan line
  for (int i = 0; i < vertical_scans; i++)
  {
    cloud_info.start_col_idx_[i] = seg_cloud_size - 1 + 5;

    for (int j = 0; j < horizontal_scans; j++)
    {
      // Skip invalid segments
      if (label_matrix(i, j) == 999999)
      {
        // LeGO-LOAM: rejected segments above the ground rows, every 5th column, as outliers
        if (config_.outlier_min_row_ >= 0 && i >= config_.outlier_min_row_ && j % 5 == 0)
        {
          outlier_points.push_back(range_image.getPoint(i, j));
        }
        continue;
      }

      // Include labeled segments and ground points
      if (label_matrix(i, j) > 0 || ground_mask(i, j) == 1)
      {
        // Skip some ground points for efficiency - SINGLE POINT OF CONTROL
        if (ground_mask(i, j) == 1)
        {
          if (j % 5 != 0 && j > 5 && j < horizontal_scans - 5)
          {
            continue;
          }
        }

        // Get point data
        Point point = range_image.getPoint(i, j);
        bool is_ground = (ground_mask(i, j) == 1);
        float range_value = range_image.range_mat_(i, j);

        // Create segmented point
        SegmentedPoint seg_point(point, label_matrix(i, j));
        seg_point.is_ground_ = is_ground;
        seg_point.col_index_ = j;
        seg_point.range_ = range_value;
        segmented_points.push_back(seg_point);

        // Fill organized cloud info
        cloud_info.is_ground_[seg_cloud_size] = is_ground;
        cloud_info.col_idx_[seg_cloud_size] = j;
        cloud_info.range_[seg_cloud_size] = range_value;
        seg_cloud_size++;
      }
    }

    cloud_info.end_col_idx_[i] = seg_cloud_size - 1 - 5;
  }

  // Resize organized cloud info to actual size
  cloud_info.col_idx_.resize(seg_cloud_size);
  cloud_info.range_.resize(seg_cloud_size);
  cloud_info.is_ground_.resize(seg_cloud_size);
}

void PlaneSegmentor::clusterPointsForPlaneExtraction(const std::vector<Point>& points, const SemiPlane& ground_plane, std::vector<Plane>& clustered_planes)
{
  if (points.empty())
    return;

  // Simple Y-coordinate clustering
  float y_mean = 0.0f;
  for (const auto& pt : points)
  {
    y_mean += pt.y_;
  }
  y_mean /= static_cast<float>(points.size());

  // Create two clusters
  Plane cluster_a, cluster_b;
  cluster_a.id_ = 0;
  cluster_b.id_ = 1;

  for (const auto& pt : points)
  {
    if (pt.y_ < y_mean)
    {
      cluster_a.points_.push_back(pt);
    }
    else
    {
      cluster_b.points_.push_back(pt);
    }
  }

  if (!cluster_a.points_.empty())
  {
    clustered_planes.push_back(cluster_a);
  }
  if (!cluster_b.points_.empty())
  {
    clustered_planes.push_back(cluster_b);
  }
}

void PlaneSegmentor::fitPlanesToClusters(const std::vector<Plane>& clustered_planes, std::vector<Plane>& fitted_planes)
{
  for (const auto& cluster : clustered_planes)
  {
    if (cluster.points_.size() < config_.min_points_per_plane_ || cluster.points_.size() > config_.max_points_per_plane_)
    {
      continue;
    }

    Plane fitted_plane;
    bool success = Ransac::process(cluster.points_, fitted_plane, config_.ransac_iterations_, config_.ransac_distance_threshold_, true);

    if (success && fitted_plane.points_.size() >= config_.min_points_per_plane_)
    {
      fitted_plane.id_ = cluster.id_;

      // Calculate centroid
      fitted_plane.centroid_ = Point(0, 0, 0);
      for (const auto& pt : fitted_plane.points_)
      {
        fitted_plane.centroid_ = fitted_plane.centroid_ + pt;
      }
      fitted_plane.centroid_ = fitted_plane.centroid_ / static_cast<float>(fitted_plane.points_.size());

      fitted_plane.setLocalRefFrame();
      fitted_planes.push_back(fitted_plane);
    }
  }
}

void PlaneSegmentor::convertToSemiPlanes(const std::vector<Plane>& fitted_planes, const SemiPlane& ground_plane, std::vector<SemiPlane>& vertical_planes)
{
  for (const auto& plane : fitted_planes)
  {
    SemiPlane semi_plane;

    bool success = QuickConvexHull::process(const_cast<Plane&>(plane), semi_plane);

    if (success && checkPlaneConsistency(semi_plane, ground_plane))
    {
      vertical_planes.push_back(semi_plane);
    }
  }
}

bool PlaneSegmentor::shouldBelongToSameSegment(float range1, float range2, bool is_horizontal) const
{
  float dmax = std::max(range1, range2);
  float dmin = std::min(range1, range2);

  // Choose angular resolution based on direction
  float alpha = is_horizontal ? ang_res_x_ : ang_res_y_;

  // Calculate beta angle
  float beta = std::atan2((dmin * std::sin(alpha)), (dmax - dmin * std::cos(alpha)));

  return beta > config_.plane_angle_threshold_;
}

bool PlaneSegmentor::validateSegment(int segment_size, int line_count) const
{
  // Large segments are always valid
  if (segment_size >= config_.large_segment_threshold_)
  {
    return true;
  }

  // Check minimum requirements
  if (segment_size >= config_.segment_min_point_count_ && line_count >= config_.segment_min_line_count_)
  {
    return true;
  }

  return false;
}

bool PlaneSegmentor::checkPlaneConsistency(const SemiPlane& plane, const SemiPlane& ground_plane) const
{
  // Check minimum area
  if (plane.area_ < config_.min_plane_area_)
  {
    return false;
  }

  // Check if plane is not horizontal (different from ground plane)
  Vec plane_normal(plane.a_, plane.b_, plane.c_);
  Vec ground_normal(ground_plane.a_, ground_plane.b_, ground_plane.c_);

  float dot_product = plane_normal.dot(ground_normal);
  if (std::abs(dot_product) > 1.0f)
  {
    return false;  // Too similar to ground plane
  }

  return true;
}

// Static member definition
constexpr std::array<std::pair<int, int>, 4> PlaneSegmentor::kNeighborOffsets;

}  // namespace vineslam_core
