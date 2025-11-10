/**
 * @file feature_mapper.cpp
 * @brief Implementation of feature mapping module
 */

#include <vineslam_core/algorithms/mapping/feature_mapper.h>

#include <iostream>
#include <iomanip>
#include <cmath>
#include <limits>

namespace vineslam_core
{

// ============================================================================
// FeatureMappingStats Implementation
// ============================================================================

void FeatureMappingStats::print() const
{
  std::cout << "\n===== Feature Mapping Statistics =====\n";
  std::cout << "Corners:\n";
  std::cout << "  Processed: " << corners_processed_ << "\n";
  std::cout << "  Inserted:  " << corners_inserted_ << "\n";
  std::cout << "  Updated:   " << corners_updated_ << "\n";
  std::cout << "  Rejected:  " << corners_rejected_ << "\n";

  std::cout << "Planars:\n";
  std::cout << "  Processed: " << planars_processed_ << "\n";
  std::cout << "  Inserted:  " << planars_inserted_ << "\n";
  std::cout << "  Updated:   " << planars_updated_ << "\n";
  std::cout << "  Rejected:  " << planars_rejected_ << "\n";

  std::cout << "Ground:\n";
  std::cout << "  Processed: " << ground_points_processed_ << "\n";
  std::cout << "  Inserted:  " << ground_points_inserted_ << "\n";
  std::cout << "  Updated:   " << ground_points_updated_ << "\n";
  std::cout << "  Rejected:  " << ground_points_rejected_ << "\n";

  std::cout << "Map Queries:\n";
  std::cout << "  Total:  " << total_map_queries_ << "\n";
  std::cout << "  Failed: " << failed_map_queries_ << "\n";
  std::cout << "======================================\n" << std::endl;
}

// ============================================================================
// FeatureMapper Implementation
// ============================================================================

FeatureMapper::FeatureMapper(const FeatureMapperConfig& config) : config_(config)
{
  new_corners_.reserve(1000);  // Pre-allocate for efficiency
  new_planars_.reserve(2000);
}

void FeatureMapper::updateConfig(const FeatureMapperConfig& config)
{
  config_ = config;
}

Tf FeatureMapper::createTransform(const Pose& robot_pose) const
{
  std::array<float, 9> rotation_matrix;
  robot_pose.toRotMatrix(rotation_matrix);

  std::array<float, 3> translation = { robot_pose.x_, robot_pose.y_, robot_pose.z_ };

  return Tf(rotation_matrix, translation);
}

bool FeatureMapper::passesQualityFilter(float intensity) const
{
  if (!config_.filter_by_intensity_)
  {
    return true;
  }

  return intensity >= config_.min_feature_intensity_;
}

// ============================================================================
// Main Mapping Methods
// ============================================================================

bool FeatureMapper::mapFeatures(const Pose& robot_pose, const std::vector<Corner>& corners, const std::vector<Planar>& planars, const std::vector<Point>& ground_points, TopologicalMap& topological_map, bool direct_insert)
{
  bool success = true;

  if (!corners.empty())
  {
    success &= mapCorners(robot_pose, corners, topological_map, direct_insert);
  }

  if (!planars.empty())
  {
    success &= mapPlanars(robot_pose, planars, topological_map, direct_insert);
  }

  if (!ground_points.empty())
  {
    success &= mapGroundPoints(robot_pose, ground_points, topological_map, direct_insert);
  }

  return success;
}

bool FeatureMapper::mapCorners(const Pose& robot_pose, const std::vector<Corner>& corners, TopologicalMap& topological_map, bool direct_insert)
{
  if (corners.empty())
  {
    return true;
  }

  // Create transformation from robot frame to map frame
  Tf robot_to_map_tf = createTransform(robot_pose);

  // Clear buffer for new corners
  new_corners_.clear();

  // Process each corner
  for (const auto& corner : corners)
  {
    if (config_.enable_statistics_)
    {
      stats_.corners_processed_++;
    }

    // Check quality filter
    if (!passesQualityFilter(corner.pos_.intensity_))
    {
      if (config_.enable_statistics_)
      {
        stats_.corners_rejected_++;
      }
      continue;
    }

    // Transform corner to map frame
    Point corner_in_map = corner.pos_ * robot_to_map_tf;

    // Process the corner
    if (!processCorner(corner_in_map, corner, topological_map))
    {
      if (config_.verbose_)
      {
        std::cerr << "[FeatureMapper] Failed to process corner at (" << corner_in_map.x_ << ", " << corner_in_map.y_ << ", " << corner_in_map.z_ << ")" << std::endl;
      }
    }
  }

  // Batch insert new corners
  for (const auto& corner : new_corners_)
  {
    bool success = false;
    if (direct_insert)
    {
      topological_map.directInsert(corner);
    }
    else
    {
      topological_map.insert(corner);
    }

    if (success)
    {
      if (config_.enable_statistics_)
      {
        stats_.corners_inserted_++;
      }
    }
    else
    {
      if (config_.verbose_)
      {
        std::cerr << "[FeatureMapper] Failed to insert corner" << std::endl;
      }
      if (config_.enable_statistics_)
      {
        stats_.corners_rejected_++;
      }
    }
  }

  return true;
}

bool FeatureMapper::mapPlanars(const Pose& robot_pose, const std::vector<Planar>& planars, TopologicalMap& topological_map, bool direct_insert)
{
  if (planars.empty())
  {
    return true;
  }

  // Create transformation from robot frame to map frame
  Tf robot_to_map_tf = createTransform(robot_pose);

  // Clear buffer for new planars
  new_planars_.clear();

  // Process each planar
  for (const auto& planar : planars)
  {
    if (config_.enable_statistics_)
    {
      stats_.planars_processed_++;
    }

    // Check quality filter
    if (!passesQualityFilter(planar.pos_.intensity_))
    {
      if (config_.enable_statistics_)
      {
        stats_.planars_rejected_++;
      }
      continue;
    }

    // Transform planar to map frame
    Point planar_in_map = planar.pos_ * robot_to_map_tf;

    // Process the planar
    if (!processPlanar(planar_in_map, planar, topological_map))
    {
      if (config_.verbose_)
      {
        std::cerr << "[FeatureMapper] Failed to process planar at (" << planar_in_map.x_ << ", " << planar_in_map.y_ << ", " << planar_in_map.z_ << ")" << std::endl;
      }
    }
  }

  // Batch insert new planars
  for (const auto& planar : new_planars_)
  {
    bool success = false;
    if (direct_insert)
    {
      topological_map.directInsert(planar);
    }
    else
    {
      topological_map.insert(planar);
    }

    if (success)
    {
      if (config_.enable_statistics_)
      {
        stats_.planars_inserted_++;
      }
    }
    else
    {
      if (config_.verbose_)
      {
        std::cerr << "[FeatureMapper] Failed to insert planar" << std::endl;
      }
      if (config_.enable_statistics_)
      {
        stats_.planars_rejected_++;
      }
    }
  }

  return true;
}

bool FeatureMapper::mapGroundPoints(const Pose& robot_pose, const std::vector<Point>& ground_points, TopologicalMap& topological_map, bool direct_insert)
{
  if (ground_points.empty())
  {
    return true;
  }

  // Create transformation from robot frame to map frame
  Tf robot_to_map_tf = createTransform(robot_pose);

  // Clear buffer for new planars
  new_ground_points_.clear();

  // Process each ground point
  for (const auto& ground_point : ground_points)
  {
    if (config_.enable_statistics_)
    {
      stats_.ground_points_processed_++;
    }

    // Transform ground point to map frame
    Point ground_point_in_map = ground_point * robot_to_map_tf;

    // Process the ground point
    if (!processGroundPoint(ground_point_in_map, topological_map))
    {
      if (config_.verbose_)
      {
        std::cerr << "[FeatureMapper] Failed to process ground point at (" << ground_point_in_map.x_ << ", " << ground_point_in_map.y_ << ", " << ground_point_in_map.z_ << ")" << std::endl;
      }
    }
  }

  // Batch insert new ground points
  for (const auto& ground_point : new_ground_points_)
  {
    bool success = false;
    if (direct_insert)
    {
      topological_map.directInsert(ground_point);
    }
    else
    {
      topological_map.insert(ground_point);
    }

    if (success)
    {
      if (config_.enable_statistics_)
      {
        stats_.ground_points_inserted_++;
      }
    }
    else
    {
      if (config_.verbose_)
      {
        std::cerr << "[FeatureMapper] Failed to insert ground point" << std::endl;
      }
      if (config_.enable_statistics_)
      {
        stats_.ground_points_rejected_++;
      }
    }
  }

  return true;
}

// ============================================================================
// Corner Processing
// ============================================================================

bool FeatureMapper::processCorner(const Point& corner_in_map, const Corner& corner_metadata, TopologicalMap& topological_map)
{
  // Search for correspondence
  Corner correspondence;
  float distance;

  if (config_.enable_statistics_)
  {
    stats_.total_map_queries_++;
  }

  if (findCornerCorrespondence(corner_in_map, topological_map, correspondence, distance))
  {
    // Found correspondence - update existing feature
    if (config_.enable_feature_averaging_ && correspondence.n_observations_ < config_.max_observations_per_feature_)
    {
      Corner updated_corner = mergeCorners(correspondence, corner_in_map, corner_metadata);

      if (topological_map.update(correspondence, updated_corner))
      {
        if (config_.enable_statistics_)
        {
          stats_.corners_updated_++;
        }
        return true;
      }
      else
      {
        if (config_.verbose_)
        {
          std::cerr << "[FeatureMapper] Failed to update corner" << std::endl;
        }
        if (config_.enable_statistics_)
        {
          stats_.failed_map_queries_++;
        }
        return false;
      }
    }
    else
    {
      // Already at max observations, skip update
      return true;
    }
  }
  else
  {
    // No correspondence found - add to new corners buffer
    Corner new_corner(corner_in_map, corner_metadata.which_plane_);
    new_corner.pos_.intensity_ = corner_metadata.pos_.intensity_;
    new_corner.n_observations_ = 1;

    new_corners_.push_back(new_corner);
    return true;
  }
}

bool FeatureMapper::findCornerCorrespondence(const Point& position, TopologicalMap& topological_map, Corner& correspondence, float& distance)
{
  // Get nearby corners from map
  std::vector<Corner> nearby_corners = topological_map.getCorners(position.x_, position.y_, position.z_, false);

  if (nearby_corners.empty())
  {
    return false;
  }

  // Find closest corner within threshold
  float best_distance = config_.corner_correspondence_threshold_;
  bool found = false;

  for (const auto& map_corner : nearby_corners)
  {
    float dist = position.distance(map_corner.pos_);

    if (dist < best_distance)
    {
      correspondence = map_corner;
      best_distance = dist;
      found = true;
    }
  }

  if (found)
  {
    distance = best_distance;
  }

  return found;
}

Corner FeatureMapper::mergeCorners(const Corner& old_corner, const Point& new_position, const Corner& new_metadata)
{
  // Calculate weighted average position
  float total_obs = static_cast<float>(old_corner.n_observations_ + 1);
  float old_weight = static_cast<float>(old_corner.n_observations_);

  Point averaged_position((old_corner.pos_.x_ * old_weight + new_position.x_) / total_obs, (old_corner.pos_.y_ * old_weight + new_position.y_) / total_obs, (old_corner.pos_.z_ * old_weight + new_position.z_) / total_obs);

  // Create updated corner
  Corner updated_corner(averaged_position, old_corner.which_plane_);
  updated_corner.n_observations_ = old_corner.n_observations_ + 1;

  // Average intensity
  updated_corner.pos_.intensity_ = (old_corner.pos_.intensity_ * old_weight + new_metadata.pos_.intensity_) / total_obs;  // TODO (André Aguiar): we were using intensity for ring number...

  return updated_corner;
}

// ============================================================================
// Planar Processing
// ============================================================================

bool FeatureMapper::processPlanar(const Point& planar_in_map, const Planar& planar_metadata, TopologicalMap& topological_map)
{
  // Search for correspondence
  Planar correspondence;
  float distance;

  if (config_.enable_statistics_)
  {
    stats_.total_map_queries_++;
  }

  if (findPlanarCorrespondence(planar_in_map, topological_map, correspondence, distance))
  {
    // Found correspondence - update existing feature
    if (config_.enable_feature_averaging_ && correspondence.n_observations_ < config_.max_observations_per_feature_)
    {
      Planar updated_planar = mergePlanars(correspondence, planar_in_map, planar_metadata);

      if (topological_map.update(correspondence, updated_planar))
      {
        if (config_.enable_statistics_)
        {
          stats_.planars_updated_++;
        }
        return true;
      }
      else
      {
        if (config_.verbose_)
        {
          std::cerr << "[FeatureMapper] Failed to update planar" << std::endl;
        }
        if (config_.enable_statistics_)
        {
          stats_.failed_map_queries_++;
        }
        return false;
      }
    }
    else
    {
      // Already at max observations, skip update
      return true;
    }
  }
  else
  {
    // No correspondence found - add to new planars buffer
    Planar new_planar(planar_in_map, planar_metadata.which_plane_);
    new_planar.pos_.intensity_ = planar_metadata.pos_.intensity_;
    new_planar.n_observations_ = 1;

    new_planars_.push_back(new_planar);
    return true;
  }
}

bool FeatureMapper::findPlanarCorrespondence(const Point& position, TopologicalMap& topological_map, Planar& correspondence, float& distance)
{
  // Get nearby planars from map
  std::vector<Planar> nearby_planars = topological_map.getPlanars(position.x_, position.y_, position.z_, false);

  if (nearby_planars.empty())
  {
    return false;
  }

  // Find closest planar within threshold
  float best_distance = config_.planar_correspondence_threshold_;
  bool found = false;

  for (const auto& map_planar : nearby_planars)
  {
    float dist = position.distance(map_planar.pos_);

    if (dist < best_distance)
    {
      correspondence = map_planar;
      best_distance = dist;
      found = true;
    }
  }

  if (found)
  {
    distance = best_distance;
  }

  return found;
}

Planar FeatureMapper::mergePlanars(const Planar& old_planar, const Point& new_position, const Planar& new_metadata)
{
  // Calculate weighted average position
  float total_obs = static_cast<float>(old_planar.n_observations_ + 1);
  float old_weight = static_cast<float>(old_planar.n_observations_);

  Point averaged_position((old_planar.pos_.x_ * old_weight + new_position.x_) / total_obs, (old_planar.pos_.y_ * old_weight + new_position.y_) / total_obs, (old_planar.pos_.z_ * old_weight + new_position.z_) / total_obs);

  // Create updated planar
  Planar updated_planar(averaged_position, old_planar.which_plane_);
  updated_planar.n_observations_ = old_planar.n_observations_ + 1;

  // Average intensity
  updated_planar.pos_.intensity_ = (old_planar.pos_.intensity_ * old_weight + new_metadata.pos_.intensity_) / total_obs;  // TODO (André Aguiar): we were using intensity for ring number...

  return updated_planar;
}

// ============================================================================
// Ground Plane Processing
// ============================================================================

bool FeatureMapper::processGroundPoint(const Point& point_in_map, TopologicalMap& topological_map)
{
  // Search for correspondence
  Point correspondence;
  float distance;

  if (config_.enable_statistics_)
  {
    stats_.total_map_queries_++;
  }

  if (findGroundPointCorrespondence(point_in_map, topological_map, correspondence, distance))
  {
    return true;  // TODO (André Aguiar): for the ground plane we are still not updating/merging features...
  }
  else
  {
    // No correspondence found - add to new ground point buffer
    new_ground_points_.push_back(point_in_map);
    return true;
  }
}

bool FeatureMapper::findGroundPointCorrespondence(const Point& position, TopologicalMap& topological_map, Point& correspondence, float& distance)
{
  // Get nearby ground points from map
  std::vector<Point> nearby_ground_points = topological_map.getGroundPoints(position.x_, position.y_, position.z_, false);

  if (nearby_ground_points.empty())
  {
    return false;
  }

  // Find closest planar within threshold
  float best_distance = config_.ground_point_correspondence_threshold_;
  bool found = false;

  for (const auto& map_ground_point : nearby_ground_points)
  {
    float dist = position.distance(map_ground_point);

    if (dist < best_distance)
    {
      correspondence = map_ground_point;
      best_distance = dist;
      found = true;
    }
  }

  if (found)
  {
    distance = best_distance;
  }

  return found;
}

}  // namespace vineslam_core
