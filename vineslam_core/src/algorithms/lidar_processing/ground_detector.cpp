#include <vineslam_core/algorithms/lidar_processing/ground_detector.h>
#include <vineslam_core/utils/constants.h>

#include <cmath>

namespace vineslam_core
{

// GroundDetectionResult Implementation
void GroundDetectionResult::reset(int rows, int cols)
{
  ground_plane_ = SemiPlane();
  raw_ground_points_.clear();
  filtered_ground_points_.clear();
  ground_mask_.resize(rows, cols);
  ground_mask_.setZero();
  ground_point_count_ = 0;
  is_valid_ = false;
}

// GroundDetector Implementation
GroundDetector::GroundDetector(const GroundDetectorConfig& config) : config_(config)
{
}

bool GroundDetector::detectGroundPlane(const RangeImage& range_image, GroundDetectionResult& result)
{
  // Reset results
  result.reset(range_image.range_mat_.rows(), range_image.range_mat_.cols());

  // Extract ground points
  std::vector<Point> ground_indices, ground_mask_indices;
  if (config_.use_flat_ground_detection_)
  {
    extractFlatGroundPoints(range_image, result.raw_ground_points_, ground_indices, ground_mask_indices);
  }
  else
  {
    extractGroundPoints(range_image, result.raw_ground_points_, ground_indices);
  }

  if (result.raw_ground_points_.empty())
  {
    std::cout << "[WARN] ground_detector -> result.raw_ground_points_.empty()\n" << std::flush;
    return false;
  }

  // Filter ground points using RANSAC
  if (config_.use_ransac_filtering_)
  {
    if (!filterGroundPointsWithRansac(result.raw_ground_points_, result.filtered_ground_points_))
    {
      std::cout << "[WARN] ground_detector -> filterGroundPointsWithRansac() failed\n" << std::flush;
      return false;
    }
  }
  else
  {
    result.filtered_ground_points_ = result.raw_ground_points_;
  }

  // Create ground semi-plane
  if (!createGroundSemiPlane(result.filtered_ground_points_, result.ground_plane_))
  {
    std::cout << "[WARN] ground_detector -> createGroundSemiPlane() failed\n" << std::flush;
    return false;
  }

  // Validate ground plane
  if (!validateGroundPlane(result.ground_plane_))
  {
    std::cout << "[WARN] ground_detector -> validateGroundPlane() failed\n" << std::flush;
    result.is_valid_ = false;
    return false;
  }

  // Mark ground points in mask (ground mask: every ground pair, not only the kept points)
  markGroundPoints(config_.ground_mask_angle_threshold_ > 0.0f && config_.use_flat_ground_detection_ ? ground_mask_indices : ground_indices, result.ground_mask_);

  result.ground_point_count_ = result.filtered_ground_points_.size();
  result.is_valid_ = true;

  return true;
}

void GroundDetector::transformGroundPlane(GroundDetectionResult& result, const Tf& transform)
{
  if (!result.is_valid_)
  {
    return;
  }

  // Transform ground plane points
  for (auto& pt : result.ground_plane_.points_)
  {
    pt = pt * transform;
  }

  for (auto& pt : result.ground_plane_.extremas_)
  {
    pt = pt * transform;
  }

  result.ground_plane_.centroid_ = result.ground_plane_.centroid_ * transform;

  // Transform raw and filtered points
  for (auto& pt : result.raw_ground_points_)
  {
    pt = pt * transform;
  }

  for (auto& pt : result.filtered_ground_points_)
  {
    pt = pt * transform;
  }
}

void GroundDetector::updateConfig(const GroundDetectorConfig& config)
{
  config_ = config;
}

void GroundDetector::extractFlatGroundPoints(const RangeImage& range_image, std::vector<Point>& ground_points, std::vector<Point>& ground_indices, std::vector<Point>& ground_mask_indices)
{
  ground_mask_indices.clear();
  const auto& range_mat = range_image.range_mat_;
  int rows = range_mat.rows();
  int cols = range_mat.cols();

  // Temporary storage for all detected ground points
  std::vector<Point> temp_ground_points;
  std::vector<Point> temp_ground_indices;

  // Extract all ground points first
  for (int j = 0; j < cols; j++)
  {
    for (int i = 0; i < config_.ground_scan_idx_ && i < rows - 1; i++)
    {
      // Check if both points are valid
      if (range_mat(i, j) < 0.0f || range_mat(i + 1, j) < 0.0f)
      {
        continue;
      }
      Point lower_pt = range_image.getPoint(i, j);
      Point upper_pt = range_image.getPoint(i + 1, j);
      float vertical_angle = calculateVerticalAngle(lower_pt, upper_pt);
      if (config_.ground_mask_angle_threshold_ > 0.0f && std::abs(vertical_angle) <= config_.ground_mask_angle_threshold_)
      {
        ground_mask_indices.emplace_back(static_cast<float>(i), static_cast<float>(j), 0.0f);
        ground_mask_indices.emplace_back(static_cast<float>(i + 1), static_cast<float>(j), 0.0f);
      }

      // Check flat ground criteria with height threshold
      // |angle|: a negative slope (e.g. the lower beam on an obstacle edge and the upper beam
      // on the floor behind it) is not flat ground either
      if (std::abs(vertical_angle) <= config_.ground_angle_threshold_ && passesHeightThreshold(lower_pt, config_.ground_height_threshold_) && passesHeightThreshold(upper_pt, config_.ground_height_threshold_))
      {
        temp_ground_points.push_back(lower_pt);
        temp_ground_points.push_back(upper_pt);
        temp_ground_indices.emplace_back(static_cast<float>(i), static_cast<float>(j), 0.0f);
        temp_ground_indices.emplace_back(static_cast<float>(i + 1), static_cast<float>(j), 0.0f);
      }
    }
  }

  // Apply downsampling if necessary
  if (config_.max_ground_points_ > 0 && temp_ground_points.size() > static_cast<size_t>(config_.max_ground_points_))
  {
    downsampleGroundPoints(temp_ground_points, temp_ground_indices, ground_points, ground_indices, config_.max_ground_points_);
  }
  else
  {
    // No downsampling needed
    ground_points = std::move(temp_ground_points);
    ground_indices = std::move(temp_ground_indices);
  }
}

void GroundDetector::downsampleGroundPoints(const std::vector<Point>& input_points, const std::vector<Point>& input_indices, std::vector<Point>& output_points, std::vector<Point>& output_indices, int max_points)
{
  if (input_points.empty() || max_points <= 0)
  {
    return;
  }

  // Voxel-based downsampling for spatial uniformity
  struct VoxelKey
  {
    int x, y, z;

    bool operator==(const VoxelKey& other) const
    {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct VoxelKeyHash
  {
    std::size_t operator()(const VoxelKey& k) const
    {
      return ((std::hash<int>()(k.x) ^ (std::hash<int>()(k.y) << 1)) >> 1) ^ (std::hash<int>()(k.z) << 1);
    }
  };

  // Calculate adaptive voxel size based on point cloud extent and desired point count
  float voxel_size = config_.ground_voxel_size_;

  // Map voxels to point indices
  std::unordered_map<VoxelKey, std::vector<size_t>, VoxelKeyHash> voxel_map;

  for (size_t i = 0; i < input_points.size(); ++i)
  {
    const Point& pt = input_points[i];
    VoxelKey key{ static_cast<int>(std::floor(pt.x_ / voxel_size)), static_cast<int>(std::floor(pt.y_ / voxel_size)), static_cast<int>(std::floor(pt.z_ / voxel_size)) };
    voxel_map[key].push_back(i);
  }

  // Reserve space
  output_points.reserve(max_points);
  output_indices.reserve(max_points);

  // Select representative point from each voxel
  for (const auto& [key, indices] : voxel_map)
  {
    if (output_points.size() >= static_cast<size_t>(max_points))
    {
      break;
    }

    // Select point closest to voxel center (most representative)
    float voxel_center_x = (key.x + 0.5f) * voxel_size;
    float voxel_center_y = (key.y + 0.5f) * voxel_size;
    float voxel_center_z = (key.z + 0.5f) * voxel_size;

    size_t best_idx = indices[0];
    float min_dist = std::numeric_limits<float>::max();

    for (size_t idx : indices)
    {
      const Point& pt = input_points[idx];
      float dist = std::pow(pt.x_ - voxel_center_x, 2) + std::pow(pt.y_ - voxel_center_y, 2) + std::pow(pt.z_ - voxel_center_z, 2);
      if (dist < min_dist)
      {
        min_dist = dist;
        best_idx = idx;
      }
    }

    output_points.push_back(input_points[best_idx]);
    output_indices.push_back(input_indices[best_idx]);
  }
}

float GroundDetector::calculateAdaptiveVoxelSize(const std::vector<Point>& points, int target_points)
{
  if (points.empty())
  {
    return config_.ground_voxel_size_;  // fallback to config
  }

  // Find bounding box
  float min_x = std::numeric_limits<float>::max();
  float max_x = std::numeric_limits<float>::lowest();
  float min_y = std::numeric_limits<float>::max();
  float max_y = std::numeric_limits<float>::lowest();

  for (const Point& pt : points)
  {
    min_x = std::min(min_x, pt.x_);
    max_x = std::max(max_x, pt.x_);
    min_y = std::min(min_y, pt.y_);
    max_y = std::max(max_y, pt.y_);
  }

  float extent_x = max_x - min_x;
  float extent_y = max_y - min_y;
  float area = extent_x * extent_y;

  // Calculate voxel size to achieve approximately target_points
  // Assuming roughly square voxels in XY plane
  float target_area_per_point = area / target_points;
  float voxel_size = std::sqrt(target_area_per_point);

  // Clamp to reasonable bounds
  float min_voxel = 0.1f;  // 10cm minimum
  float max_voxel = 2.0f;  // 2m maximum

  return std::clamp(voxel_size, min_voxel, max_voxel);
}

void GroundDetector::extractGroundPoints(const RangeImage& range_image, std::vector<Point>& ground_points, std::vector<Point>& ground_indices)
{
  const auto& range_mat = range_image.range_mat_;
  int rows = range_mat.rows();
  int cols = range_mat.cols();

  for (int j = 0; j < cols; j++)
  {
    for (int i = 0; i < config_.ground_scan_idx_ && i < rows - 1; i++)
    {
      // Check if both points are valid
      if (range_mat(i, j) < 0.0f || range_mat(i + 1, j) < 0.0f)
      {
        continue;
      }

      Point lower_pt = range_image.getPoint(i, j);
      Point upper_pt = range_image.getPoint(i + 1, j);

      float vertical_angle = calculateVerticalAngle(lower_pt, upper_pt);

      // Check general ground criteria
      if (std::abs(vertical_angle) <= config_.ground_angle_threshold_)
      {
        ground_points.push_back(lower_pt);
        ground_points.push_back(upper_pt);
        ground_indices.emplace_back(static_cast<float>(i), static_cast<float>(j), 0.0f);
        ground_indices.emplace_back(static_cast<float>(i + 1), static_cast<float>(j), 0.0f);
      }
    }
  }
}

bool GroundDetector::filterGroundPointsWithRansac(const std::vector<Point>& raw_points, std::vector<Point>& filtered_points)
{
  if (raw_points.size() < 3)
  {
    return false;
  }

  // Create Plane structure for RANSAC
  Plane input_plane, output_plane;
  input_plane.points_ = raw_points;

  // Apply RANSAC filtering
  bool success = Ransac::process(input_plane.points_, output_plane, config_.ransac_iterations_, config_.ransac_distance_threshold_, true);

  if (!success || output_plane.points_.empty())
  {
    return false;
  }

  filtered_points = output_plane.points_;
  return true;
}

bool GroundDetector::createGroundSemiPlane(const std::vector<Point>& filtered_points, SemiPlane& ground_plane)
{
  if (filtered_points.empty())
  {
    return false;
  }

  // Create plane from filtered points
  Plane temp_plane;
  temp_plane.points_ = filtered_points;

  // Calculate centroid
  temp_plane.centroid_ = Point(0, 0, 0);
  for (const auto& pt : filtered_points)
  {
    temp_plane.centroid_ = temp_plane.centroid_ + pt;
  }
  temp_plane.centroid_ = temp_plane.centroid_ / static_cast<float>(filtered_points.size());

  // Create convex hull to form semi-plane
  bool success = QuickConvexHull::process(temp_plane, ground_plane);

  return success;
}

void GroundDetector::markGroundPoints(const std::vector<Point>& ground_indices, Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic>& ground_mask)
{
  for (const auto& index : ground_indices)
  {
    int i = static_cast<int>(index.x_);
    int j = static_cast<int>(index.y_);

    if (i >= 0 && i < ground_mask.rows() && j >= 0 && j < ground_mask.cols())
    {
      ground_mask(i, j) = 1;
    }
  }
}

bool GroundDetector::validateGroundPlane(const SemiPlane& ground_plane) const
{
  // Check minimum area
  if (ground_plane.area_ < config_.min_ground_area_)
  {
    return false;
  }

  // Check if plane has valid points
  if (ground_plane.points_.empty())
  {
    return false;
  }

  return true;
}

float GroundDetector::calculateVerticalAngle(const Point& lower_pt, const Point& upper_pt) const
{
  float dX = upper_pt.x_ - lower_pt.x_;
  float dY = upper_pt.y_ - lower_pt.y_;
  float dZ = upper_pt.z_ - lower_pt.z_;

  float horizontal_dist = std::sqrt(dX * dX + dY * dY);
  return std::atan2(dZ, horizontal_dist);
}

bool GroundDetector::passesHeightThreshold(const Point& point, float sensor_height) const
{
  // Disabled when the sensor height is not configured (<= 0); otherwise ground points must lie
  // more than half the sensor height below the sensor (points are in the sensor frame)
  if (sensor_height <= 0.0f)
  {
    return true;
  }
  return point.z_ < -sensor_height / 2.0f;
}

}  // namespace vineslam_core
