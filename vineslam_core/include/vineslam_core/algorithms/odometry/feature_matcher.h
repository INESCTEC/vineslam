#pragma once

#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/point.h>

#include <vector>
#include <memory>

namespace vineslam_core
{

/**
 * @brief Configuration for feature matching
 */
struct FeatureMatcherConfig
{
  float max_correspondence_distance_ = 1.0f;  ///< Maximum distance for valid correspondence (meters)
  int min_corner_correspondences_ = 10;       ///< Minimum corner matches required
  int min_planar_correspondences_ = 50;       ///< Minimum planar matches required

  float corner_distance_threshold_ = 0.1f;   ///< Max point-to-line distance for corners (meters)
  float planar_distance_threshold_ = 0.05f;  ///< Max point-to-plane distance for planars (meters)

  int knn_search_radius_ = 1;         ///< K for KNN search
  float scan_line_threshold_ = 2.5f;  ///< Max scan line difference for correspondence
};

/**
 * @brief Corner feature correspondence (point-to-line)
 *
 * Represents a match between a current corner point and a line
 * formed by two points in the previous frame.
 */
struct CornerCorrespondence
{
  Corner current_point_;    ///< Current frame corner
  Corner previous_point1_;  ///< Previous frame line endpoint 1
  Corner previous_point2_;  ///< Previous frame line endpoint 2
  float distance_;          ///< Point-to-line distance

  CornerCorrespondence() : distance_(0.0f)
  {
  }
};

/**
 * @brief Planar feature correspondence (point-to-plane)
 *
 * Represents a match between a current planar point and a plane
 * formed by three points in the previous frame.
 */
struct PlanarCorrespondence
{
  Planar current_point_;    ///< Current frame planar point
  Planar previous_point1_;  ///< Previous frame plane point 1
  Planar previous_point2_;  ///< Previous frame plane point 2
  Planar previous_point3_;  ///< Previous frame plane point 3
  float distance_;          ///< Point-to-plane distance

  PlanarCorrespondence() : distance_(0.0f)
  {
  }
};

/**
 * @brief Simple KD-tree structure for 3D point search
 *
 * This is a lightweight wrapper that can be implemented with
 * different backends (PCL, nanoflann, custom implementation)
 */
class KDTree3D
{
public:
  KDTree3D() = default;
  virtual ~KDTree3D() = default;

  /**
   * @brief Build tree from point cloud
   * @param points Vector of 3D points
   */
  virtual void buildTree(const std::vector<Point>& points) = 0;

  /**
   * @brief Find K nearest neighbors
   * @param query Query point
   * @param k Number of neighbors
   * @param indices Output indices of nearest neighbors
   * @param distances Output squared distances to nearest neighbors
   * @return Number of neighbors found
   */
  virtual int nearestKSearch(const Point& query, int k, std::vector<int>& indices, std::vector<float>& distances) = 0;

  /**
   * @brief Check if tree is built
   */
  virtual bool isBuilt() const = 0;
};

/**
 * @brief Simple KD-tree implementation for feature matching
 *
 * Basic implementation suitable for small-to-medium point clouds.
 * Can be replaced with PCL's KdTreeFLANN for better performance.
 */
class SimpleKDTree : public KDTree3D
{
public:
  void buildTree(const std::vector<Point>& points) override;
  int nearestKSearch(const Point& query, int k, std::vector<int>& indices, std::vector<float>& distances) override;
  bool isBuilt() const override
  {
    return !points_.empty();
  }

private:
  std::vector<Point> points_;
};

/**
 * @brief Feature matcher for LiDAR odometry
 *
 * Finds correspondences between current and previous frame features
 * using nearest neighbor search and geometric constraints.
 */
class FeatureMatcher
{
public:
  /**
   * @brief Constructor with configuration
   * @param config Feature matching configuration
   */
  explicit FeatureMatcher(const FeatureMatcherConfig& config);

  /**
   * @brief Find corner correspondences using point-to-line metric
   *
   * For each corner in the current frame, finds the closest corner in
   * the previous frame, then searches for a second point on a different
   * scan line to form a line. The correspondence is validated by checking
   * the point-to-line distance.
   *
   * @param current_corners Current frame corners
   * @param previous_corners Previous frame corners
   * @param current_estimate Current transformation estimate
   * @return Vector of valid corner correspondences
   */
  std::vector<CornerCorrespondence> findCornerCorrespondences(const std::vector<Corner>& current_corners, const std::vector<Corner>& previous_corners, const Pose& current_estimate);

  /**
   * @brief Find planar correspondences using point-to-plane metric
   *
   * For each planar point in the current frame, finds the closest planar
   * point in the previous frame, then searches for two additional points
   * on different scan lines to form a plane. The correspondence is validated
   * by checking the point-to-plane distance.
   *
   * @param current_planars Current frame planar points
   * @param previous_planars Previous frame planar points
   * @param current_estimate Current transformation estimate
   * @return Vector of valid planar correspondences
   */
  std::vector<PlanarCorrespondence> findPlanarCorrespondences(const std::vector<Planar>& current_planars, const std::vector<Planar>& previous_planars, const Pose& current_estimate);

  /**
   * @brief Build KD-trees for efficient nearest neighbor search
   *
   * Must be called before finding correspondences with new previous frame.
   *
   * @param corners Previous frame corners
   * @param planars Previous frame planars
   */
  void buildKDTrees(const std::vector<Corner>& corners, const std::vector<Planar>& planars);

  /**
   * @brief Update configuration
   * @param config New configuration
   */
  void updateConfig(const FeatureMatcherConfig& config);

  /**
   * @brief Get current configuration
   */
  FeatureMatcherConfig getConfig() const
  {
    return config_;
  }

private:
  FeatureMatcherConfig config_;

  std::unique_ptr<KDTree3D> kdtree_corners_;
  std::unique_ptr<KDTree3D> kdtree_planars_;

  /**
   * @brief Transform a point by a pose
   * @param pt Point to transform
   * @param transform Transformation pose
   * @return Transformed point
   */
  Point transformPoint(const Point& pt, const Pose& transform) const;

  /**
   * @brief Validate corner correspondence
   * @param corresp Correspondence to validate
   * @return True if valid
   */
  bool isValidCornerCorrespondence(const CornerCorrespondence& corresp) const;

  /**
   * @brief Validate planar correspondence
   * @param corresp Correspondence to validate
   * @return True if valid
   */
  bool isValidPlanarCorrespondence(const PlanarCorrespondence& corresp) const;

  /**
   * @brief Calculate point-to-line distance
   * @param point Query point
   * @param line_pt1 Line endpoint 1
   * @param line_pt2 Line endpoint 2
   * @return Perpendicular distance from point to line
   */
  float calculatePointToLineDistance(const Point& point, const Point& line_pt1, const Point& line_pt2) const;

  /**
   * @brief Calculate point-to-plane distance
   * @param point Query point
   * @param plane_pt1 Plane point 1
   * @param plane_pt2 Plane point 2
   * @param plane_pt3 Plane point 3
   * @return Perpendicular distance from point to plane
   */
  float calculatePointToPlaneDistance(const Point& point, const Point& plane_pt1, const Point& plane_pt2, const Point& plane_pt3) const;
};

}  // namespace vineslam_core
