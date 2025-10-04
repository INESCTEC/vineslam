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
  std::vector<Point> ground_indices;
  if (config_.use_flat_ground_detection_)
  {
    extractFlatGroundPoints(range_image, result.raw_ground_points_, ground_indices);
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
  if (!filterGroundPointsWithRansac(result.raw_ground_points_, result.filtered_ground_points_))
  {
    std::cout << "[WARN] ground_detector -> filterGroundPointsWithRansac() failed\n" << std::flush;
    return false;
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

  // Mark ground points in mask
  markGroundPoints(ground_indices, result.ground_mask_);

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

void GroundDetector::extractFlatGroundPoints(const RangeImage& range_image, std::vector<Point>& ground_points, std::vector<Point>& ground_indices)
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

      // Check flat ground criteria with height threshold
      if (vertical_angle <= config_.ground_angle_threshold_ && passesHeightThreshold(lower_pt, config_.ground_height_threshold_) && passesHeightThreshold(upper_pt, config_.ground_height_threshold_))
      {
        ground_points.push_back(lower_pt);
        ground_points.push_back(upper_pt);
        ground_indices.emplace_back(static_cast<float>(i), static_cast<float>(j), 0.0f);
        ground_indices.emplace_back(static_cast<float>(i + 1), static_cast<float>(j), 0.0f);
      }
    }
  }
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
      if (vertical_angle <= config_.ground_angle_threshold_)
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
  return std::abs(point.z_) > (-sensor_height / 2.0f);
}

}  // namespace vineslam_core
