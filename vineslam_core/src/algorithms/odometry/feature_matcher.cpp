#include <vineslam_core/algorithms/odometry/feature_matcher.h>

#include <cmath>
#include <algorithm>
#include <iostream>

namespace vineslam_core
{

// ============================================================================
// SimpleKDTree Implementation
// ============================================================================

void SimpleKDTree::buildTree(const std::vector<Point>& points)
{
  points_ = points;
}

int SimpleKDTree::nearestKSearch(const Point& query, int k, std::vector<int>& indices, std::vector<float>& distances)
{
  if (points_.empty())
  {
    return 0;
  }

  // Simple brute-force nearest neighbor search
  std::vector<std::pair<float, int>> dist_idx;
  dist_idx.reserve(points_.size());

  for (size_t i = 0; i < points_.size(); ++i)
  {
    float dist_sq = query.sqDistance(points_[i]);
    dist_idx.emplace_back(dist_sq, static_cast<int>(i));
  }

  // Partial sort to get k nearest
  int actual_k = std::min(k, static_cast<int>(dist_idx.size()));
  std::partial_sort(dist_idx.begin(), dist_idx.begin() + actual_k, dist_idx.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

  indices.clear();
  distances.clear();
  indices.reserve(actual_k);
  distances.reserve(actual_k);

  for (int i = 0; i < actual_k; ++i)
  {
    indices.push_back(dist_idx[i].second);
    distances.push_back(dist_idx[i].first);
  }

  return actual_k;
}

// ============================================================================
// FeatureMatcher Implementation
// ============================================================================

FeatureMatcher::FeatureMatcher(const FeatureMatcherConfig& config) : config_(config)
{
  kdtree_corners_ = std::make_unique<SimpleKDTree>();
  kdtree_planars_ = std::make_unique<SimpleKDTree>();
}

void FeatureMatcher::buildKDTrees(const std::vector<Corner>& corners, const std::vector<Planar>& planars)
{
  // Build corner KD-tree
  std::vector<Point> corner_points;
  corner_points.reserve(corners.size());
  for (const auto& corner : corners)
  {
    corner_points.push_back(corner.pos_);
  }
  kdtree_corners_->buildTree(corner_points);

  // Build planar KD-tree
  std::vector<Point> planar_points;
  planar_points.reserve(planars.size());
  for (const auto& planar : planars)
  {
    planar_points.push_back(planar.pos_);
  }
  kdtree_planars_->buildTree(planar_points);
}

std::vector<CornerCorrespondence> FeatureMatcher::findCornerCorrespondences(const std::vector<Corner>& current_corners, const std::vector<Corner>& previous_corners, const Pose& current_estimate)
{
  std::vector<CornerCorrespondence> correspondences;

  if (!kdtree_corners_->isBuilt() || previous_corners.empty())
  {
    return correspondences;
  }

  correspondences.reserve(current_corners.size());

  int total_checked = 0;
  int nn_found = 0;
  int nn_too_far = 0;
  int second_point_not_found = 0;
  int distance_rejected = 0;
  int valid_added = 0;

  // Track min/max distances for debugging
  float min_nn_dist = std::numeric_limits<float>::max();
  float max_nn_dist = 0.0f;

  for (const auto& current_corner : current_corners)
  {
    total_checked++;

    // Transform current point to previous frame
    Point transformed_pt = transformPoint(current_corner.pos_, current_estimate);

    // Find nearest neighbor in previous frame
    std::vector<int> indices;
    std::vector<float> distances;
    int found = kdtree_corners_->nearestKSearch(transformed_pt, 1, indices, distances);

    if (found == 0)
    {
      continue;
    }

    nn_found++;

    // Track distance statistics
    float nn_dist = std::sqrt(distances[0]);
    min_nn_dist = std::min(min_nn_dist, nn_dist);
    max_nn_dist = std::max(max_nn_dist, nn_dist);

    // Check distance threshold (use squared distance)
    if (distances[0] > config_.max_correspondence_distance_ * config_.max_correspondence_distance_)
    {
      nn_too_far++;
      continue;
    }

    int closest_idx = indices[0];
    const Corner& closest_corner = previous_corners[closest_idx];

    // Search for second point on different scan line to form line
    int second_idx = -1;
    float min_dist_sq = config_.max_correspondence_distance_ * config_.max_correspondence_distance_;

    // Search forward
    for (size_t j = closest_idx + 1; j < previous_corners.size(); ++j)
    {
      float scan_diff = std::abs(static_cast<int>(previous_corners[j].pos_.intensity_) - static_cast<int>(closest_corner.pos_.intensity_));

      if (scan_diff > config_.scan_line_threshold_)
      {
        break;
      }

      float dist_sq = transformed_pt.sqDistance(previous_corners[j].pos_);
      if (scan_diff > 0 && dist_sq < min_dist_sq)
      {
        min_dist_sq = dist_sq;
        second_idx = static_cast<int>(j);
      }
    }

    // Search backward if not found
    if (second_idx == -1)
    {
      for (int j = closest_idx - 1; j >= 0; --j)
      {
        float scan_diff = std::abs(static_cast<int>(previous_corners[j].pos_.intensity_) - static_cast<int>(closest_corner.pos_.intensity_));

        if (scan_diff > config_.scan_line_threshold_)
        {
          break;
        }

        float dist_sq = transformed_pt.sqDistance(previous_corners[j].pos_);
        if (scan_diff > 0 && dist_sq < min_dist_sq)
        {
          min_dist_sq = dist_sq;
          second_idx = j;
        }
      }
    }

    // Create correspondence if second point found
    if (second_idx != -1)
    {
      CornerCorrespondence corresp;
      corresp.current_point_ = current_corner;
      corresp.previous_point1_ = closest_corner;
      corresp.previous_point2_ = previous_corners[second_idx];

      // Calculate point-to-line distance
      corresp.distance_ = calculatePointToLineDistance(transformed_pt, corresp.previous_point1_.pos_, corresp.previous_point2_.pos_);

      if (isValidCornerCorrespondence(corresp))
      {
        correspondences.push_back(corresp);
        valid_added++;
      }
      else
      {
        distance_rejected++;
      }
    }
    else
    {
      second_point_not_found++;
    }
  }

  return correspondences;
}

std::vector<PlanarCorrespondence> FeatureMatcher::findPlanarCorrespondences(const std::vector<Planar>& current_planars, const std::vector<Planar>& previous_planars, const Pose& current_estimate)
{
  std::vector<PlanarCorrespondence> correspondences;

  if (!kdtree_planars_->isBuilt() || previous_planars.empty())
  {
    return correspondences;
  }

  correspondences.reserve(current_planars.size());

  int valid_added = 0;
  float min_nn_dist = std::numeric_limits<float>::max();
  float max_nn_dist = 0.0f;

  for (const auto& current_planar : current_planars)
  {
    // Transform current point to previous frame
    Point transformed_pt = transformPoint(current_planar.pos_, current_estimate);

    // Find nearest neighbor in previous frame
    std::vector<int> indices;
    std::vector<float> distances;
    int found = kdtree_planars_->nearestKSearch(transformed_pt, 1, indices, distances);

    if (found == 0 || distances[0] > config_.max_correspondence_distance_ * config_.max_correspondence_distance_)
    {
      continue;
    }

    float nn_dist = std::sqrt(distances[0]);
    min_nn_dist = std::min(min_nn_dist, nn_dist);
    max_nn_dist = std::max(max_nn_dist, nn_dist);

    int closest_idx = indices[0];
    const Planar& closest_planar = previous_planars[closest_idx];

    // Search for second and third points on different scan lines to form plane
    int second_idx = -1;
    int third_idx = -1;
    float min_dist_sq2 = config_.max_correspondence_distance_ * config_.max_correspondence_distance_;
    float min_dist_sq3 = config_.max_correspondence_distance_ * config_.max_correspondence_distance_;

    // Search forward for second point
    for (size_t j = closest_idx + 1; j < previous_planars.size(); ++j)
    {
      float scan_diff = std::abs(static_cast<int>(previous_planars[j].pos_.intensity_) - static_cast<int>(closest_planar.pos_.intensity_));

      if (scan_diff > config_.scan_line_threshold_)
      {
        break;
      }

      float dist_sq = transformed_pt.sqDistance(previous_planars[j].pos_);
      if (scan_diff <= 0 && dist_sq < min_dist_sq2)
      {
        min_dist_sq2 = dist_sq;
        second_idx = static_cast<int>(j);
      }
      else if (scan_diff > 0 && dist_sq < min_dist_sq3)
      {
        min_dist_sq3 = dist_sq;
        third_idx = static_cast<int>(j);
      }
    }

    // Search backward if not found
    for (int j = closest_idx - 1; j >= 0; --j)
    {
      float scan_diff = std::abs(static_cast<int>(previous_planars[j].pos_.intensity_) - static_cast<int>(closest_planar.pos_.intensity_));

      if (scan_diff > config_.scan_line_threshold_)
      {
        break;
      }

      float dist_sq = transformed_pt.sqDistance(previous_planars[j].pos_);
      if (scan_diff <= 0 && dist_sq < min_dist_sq2 && second_idx == -1)
      {
        min_dist_sq2 = dist_sq;
        second_idx = j;
      }
      else if (scan_diff > 0 && dist_sq < min_dist_sq3 && third_idx == -1)
      {
        min_dist_sq3 = dist_sq;
        third_idx = j;
      }
    }

    // Create correspondence if all three points found
    if (second_idx != -1 && third_idx != -1)
    {
      PlanarCorrespondence corresp;
      corresp.current_point_ = current_planar;
      corresp.previous_point1_ = closest_planar;
      corresp.previous_point2_ = previous_planars[second_idx];
      corresp.previous_point3_ = previous_planars[third_idx];

      // Calculate point-to-plane distance
      corresp.distance_ = calculatePointToPlaneDistance(transformed_pt, corresp.previous_point1_.pos_, corresp.previous_point2_.pos_, corresp.previous_point3_.pos_);

      if (isValidPlanarCorrespondence(corresp))
      {
        correspondences.push_back(corresp);
        valid_added++;
      }
    }
  }

  return correspondences;
}

void FeatureMatcher::updateConfig(const FeatureMatcherConfig& config)
{
  config_ = config;
}

Point FeatureMatcher::transformPoint(const Point& pt, const Pose& transform) const
{
  Tf tf = transform.toTf();
  return pt * tf;
}

bool FeatureMatcher::isValidCornerCorrespondence(const CornerCorrespondence& corresp) const
{
  return corresp.distance_ < config_.corner_distance_threshold_;
}

bool FeatureMatcher::isValidPlanarCorrespondence(const PlanarCorrespondence& corresp) const
{
  return std::abs(corresp.distance_) < config_.planar_distance_threshold_;
}

float FeatureMatcher::calculatePointToLineDistance(const Point& point, const Point& line_pt1, const Point& line_pt2) const
{
  // Vector from line_pt1 to line_pt2
  float dx = line_pt2.x_ - line_pt1.x_;
  float dy = line_pt2.y_ - line_pt1.y_;
  float dz = line_pt2.z_ - line_pt1.z_;

  // Vector from line_pt1 to point
  float px = point.x_ - line_pt1.x_;
  float py = point.y_ - line_pt1.y_;
  float pz = point.z_ - line_pt1.z_;

  // Cross product: (p - line_pt1) × (line_pt2 - line_pt1)
  float cx = py * dz - pz * dy;
  float cy = pz * dx - px * dz;
  float cz = px * dy - py * dx;

  // Magnitude of cross product
  float cross_mag = std::sqrt(cx * cx + cy * cy + cz * cz);

  // Magnitude of line direction vector
  float line_length = std::sqrt(dx * dx + dy * dy + dz * dz);

  if (line_length < 1e-6f)
  {
    return point.distance(line_pt1);
  }

  // Distance = |cross product| / |line direction|
  return cross_mag / line_length;
}

float FeatureMatcher::calculatePointToPlaneDistance(const Point& point, const Point& plane_pt1, const Point& plane_pt2, const Point& plane_pt3) const
{
  // Two vectors in the plane
  float v1x = plane_pt2.x_ - plane_pt1.x_;
  float v1y = plane_pt2.y_ - plane_pt1.y_;
  float v1z = plane_pt2.z_ - plane_pt1.z_;

  float v2x = plane_pt3.x_ - plane_pt1.x_;
  float v2y = plane_pt3.y_ - plane_pt1.y_;
  float v2z = plane_pt3.z_ - plane_pt1.z_;

  // Normal vector = v1 × v2
  float nx = v1y * v2z - v1z * v2y;
  float ny = v1z * v2x - v1x * v2z;
  float nz = v1x * v2y - v1y * v2x;

  // Normalize
  float norm = std::sqrt(nx * nx + ny * ny + nz * nz);
  if (norm < 1e-6f)
  {
    return 0.0f;
  }

  nx /= norm;
  ny /= norm;
  nz /= norm;

  // Vector from plane_pt1 to point
  float px = point.x_ - plane_pt1.x_;
  float py = point.y_ - plane_pt1.y_;
  float pz = point.z_ - plane_pt1.z_;

  // Distance = dot product of (point - plane_pt1) with normal
  return px * nx + py * ny + pz * nz;
}

}  // namespace vineslam_core
