/**
 * @file feature_mapper.h
 * @brief Feature mapping module for inserting and updating features in global map
 *
 * This module handles the insertion and update of LiDAR features (corners and planars)
 * into the global TopologicalMap with correspondence search and feature averaging.
 */

#pragma once

#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/maps/topological_map.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <vector>
#include <memory>

namespace vineslam_core
{

/**
 * @struct FeatureMapperConfig
 * @brief Configuration parameters for feature mapping
 */
struct FeatureMapperConfig
{
  // Correspondence search thresholds
  float corner_correspondence_threshold_ = 0.20f;        ///< Max distance for corner correspondence (m)
  float planar_correspondence_threshold_ = 0.20f;        ///< Max distance for planar correspondence (m)
  float ground_point_correspondence_threshold_ = 0.20f;  ///< Max distance for planar correspondence (m)

  // Feature merging
  bool enable_feature_averaging_ = true;    ///< Enable averaging of feature positions
  int max_observations_per_feature_ = 100;  ///< Maximum observation count before stopping averaging

  // Quality filters
  float min_feature_intensity_ = 0.0f;  ///< Minimum intensity/quality to accept feature
  bool filter_by_intensity_ = false;    ///< Enable intensity-based filtering

  // Debug/statistics
  bool enable_statistics_ = true;  ///< Collect mapping statistics
  bool verbose_ = false;           ///< Print debug information
};

/**
 * @struct FeatureMappingStats
 * @brief Statistics collected during feature mapping
 */
struct FeatureMappingStats
{
  // Corner statistics
  int corners_processed_ = 0;
  int corners_inserted_ = 0;
  int corners_updated_ = 0;
  int corners_rejected_ = 0;

  // Planar statistics
  int planars_processed_ = 0;
  int planars_inserted_ = 0;
  int planars_updated_ = 0;
  int planars_rejected_ = 0;

  // Planar statistics
  int ground_points_processed_ = 0;
  int ground_points_inserted_ = 0;
  // Ground points are only inserted or rejected (never merged): no updated counter
  int ground_points_rejected_ = 0;

  // Overall
  int total_map_queries_ = 0;
  int failed_map_queries_ = 0;

  void reset()
  {
    corners_processed_ = corners_inserted_ = corners_updated_ = corners_rejected_ = 0;
    planars_processed_ = planars_inserted_ = planars_updated_ = planars_rejected_ = 0;
    ground_points_processed_ = ground_points_inserted_ = ground_points_rejected_ = 0;
    total_map_queries_ = failed_map_queries_ = 0;
  }

  void print() const;
};

/**
 * @class FeatureMapper
 * @brief Handles insertion and update of features in the global map
 *
 * This class provides methods to:
 * - Insert new corner and planar features into TopologicalMap
 * - Search for correspondences with existing features
 * - Update feature positions through weighted averaging
 * - Optionally update 2D occupancy grid from 3D features
 */
class FeatureMapper
{
public:
  /**
   * @brief Constructor
   * @param config Configuration parameters
   */
  explicit FeatureMapper(const FeatureMapperConfig& config = FeatureMapperConfig());

  /**
   * @brief Map corner features into global map
   * @param robot_pose Current robot pose in map frame
   * @param corners Corner features in robot frame
   * @param topological_map Global map to insert features into
   * @return True if mapping was successful
   */
  bool mapCorners(const Pose& robot_pose, const std::vector<Corner>& corners, TopologicalMap& topological_map, bool direct_insert = false);

  /**
   * @brief Map planar features into global map
   * @param robot_pose Current robot pose in map frame
   * @param planars Planar features in robot frame
   * @param topological_map Global map to insert features into
   * @return True if mapping was successful
   */
  bool mapPlanars(const Pose& robot_pose, const std::vector<Planar>& planars, TopologicalMap& topological_map, bool direct_insert = false);

  /**
   * @brief Map ground plane features into global map
   * @param robot_pose Current robot pose in map frame
   * @param ground_points Ground Plane features in robot frame
   * @param topological_map Global map to insert features into
   * @return True if mapping was successful
   */
  bool mapGroundPoints(const Pose& robot_pose, const std::vector<Point>& ground_points, TopologicalMap& topological_map, bool direct_insert = false);

  /**
   * @brief Map both corner and planar features
   * @param robot_pose Current robot pose in map frame
   * @param corners Corner features in robot frame
   * @param planars Planar features in robot frame
   * @param topological_map Global map to insert features into
   * @return True if mapping was successful
   */
  bool mapFeatures(const Pose& robot_pose, const std::vector<Corner>& corners, const std::vector<Planar>& planars, const std::vector<Point>& ground_points, TopologicalMap& topological_map, bool direct_insert = false);

  /**
   * @brief Get current configuration
   */
  const FeatureMapperConfig& getConfig() const
  {
    return config_;
  }

  /**
   * @brief Update configuration
   */
  void updateConfig(const FeatureMapperConfig& config);

  /**
   * @brief Get accumulated statistics
   */
  const FeatureMappingStats& getStats() const
  {
    return stats_;
  }

  /**
   * @brief Reset statistics
   */
  void resetStats()
  {
    stats_.reset();
  }

private:
  // ========================================================================
  // Corner Mapping Methods
  // ========================================================================

  /**
   * @brief Process a single corner feature
   * @param corner_in_map Corner position in map frame
   * @param corner_metadata Original corner with metadata
   * @param topological_map Global map
   * @return True if successfully processed
   */
  bool processCorner(const Point& corner_in_map, const Corner& corner_metadata, TopologicalMap& topological_map);

  /**
   * @brief Search for corner correspondence in map
   * @param position Position to search around
   * @param topological_map Map to search in
   * @param correspondence Output: found correspondence
   * @param distance Output: distance to correspondence
   * @return True if correspondence found
   */
  bool findCornerCorrespondence(const Point& position, TopologicalMap& topological_map, Corner& correspondence, float& distance);

  /**
   * @brief Create new corner from correspondence
   * @param old_corner Existing corner in map
   * @param new_position New observation position
   * @param new_metadata New observation metadata
   * @return Updated corner
   */
  Corner mergeCorners(const Corner& old_corner, const Point& new_position, const Corner& new_metadata);

  // ========================================================================
  // Planar Mapping Methods
  // ========================================================================

  /**
   * @brief Process a single planar feature
   * @param planar_in_map Planar position in map frame
   * @param planar_metadata Original planar with metadata
   * @param topological_map Global map
   * @return True if successfully processed
   */
  bool processPlanar(const Point& planar_in_map, const Planar& planar_metadata, TopologicalMap& topological_map);

  /**
   * @brief Search for planar correspondence in map
   * @param position Position to search around
   * @param topological_map Map to search in
   * @param correspondence Output: found correspondence
   * @param distance Output: distance to correspondence
   * @return True if correspondence found
   */
  bool findPlanarCorrespondence(const Point& position, TopologicalMap& topological_map, Planar& correspondence, float& distance);

  /**
   * @brief Create new planar from correspondence
   * @param old_planar Existing planar in map
   * @param new_position New observation position
   * @param new_metadata New observation metadata
   * @return Updated planar
   */
  Planar mergePlanars(const Planar& old_planar, const Point& new_position, const Planar& new_metadata);

  // ========================================================================
  // Ground Plane Mapping Methods
  // ========================================================================

  /**
   * @brief Process a single ground plane feature
   * @param ground_point_in_map Ground point position in map frame
   * @param topological_map Global map
   * @return True if successfully processed
   */
  bool processGroundPoint(const Point& ground_point_in_map, TopologicalMap& topological_map);

  /**
   * @brief Search for ground plane correspondence in map
   * @param position Position to search around
   * @param topological_map Map to search in
   * @param correspondence Output: found correspondence
   * @param distance Output: distance to correspondence
   * @return True if correspondence found
   */
  bool findGroundPointCorrespondence(const Point& position, TopologicalMap& topological_map, Point& correspondence, float& distance);

  // ========================================================================
  // Utility Methods
  // ========================================================================

  /**
   * @brief Check if feature passes quality filters
   * @param intensity Feature intensity/quality
   * @return True if feature should be accepted
   */
  bool passesQualityFilter(float intensity) const;

  /**
   * @brief Transform feature from robot frame to map frame
   * @param robot_pose Robot pose in map frame
   * @return Transformation matrix
   */
  Tf createTransform(const Pose& robot_pose) const;

  // ========================================================================
  // Member Variables
  // ========================================================================

  FeatureMapperConfig config_;  ///< Configuration parameters
  FeatureMappingStats stats_;   ///< Accumulated statistics

  // Buffers for batch operations
  std::vector<Corner> new_corners_;       ///< Corners to insert
  std::vector<Planar> new_planars_;       ///< Planars to insert
  std::vector<Point> new_ground_points_;  ///< Ground points to insert
};

}  // namespace vineslam_core
