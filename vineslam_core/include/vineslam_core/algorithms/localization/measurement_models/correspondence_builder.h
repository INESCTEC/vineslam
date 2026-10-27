/**
 * @file correspondence_builder.h
 * @brief Scan-to-map geometric correspondences (planes and lines) built once per update
 *
 * Fase 1 (F1.2) of the v3 hybrid particle filter: instead of every particle searching the map
 * for the nearest point of every feature, the map neighbourhood of each feature is searched once
 * at a reference pose (the mean of the predicted particles) and summarised by a local primitive
 * fitted to the map points only: a plane for planar features and ground points, a line for
 * corners. Each particle then only evaluates the distance of its own transformed feature to that
 * primitive (see GeometricCorrespondence::residual()).
 *
 * The reference pose only selects which part of the map is used; the primitive itself carries
 * no pose error. checkAssociations() measures how often a particle would have selected a
 * different primitive with its own pose.
 */

#pragma once

#include <vineslam_core/algorithms/localization/particle.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/tf.h>
#include <vineslam_core/data_structures/maps/topological_map.h>

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace vineslam_core
{

/** @brief Kind of scan feature a correspondence was built from */
enum class FeatureKind : uint8_t
{
  CORNER = 0,
  PLANAR = 1,
  GROUND = 2,
};

/** @brief Geometric primitive fitted to the map neighbours of a feature */
enum class PrimitiveType : uint8_t
{
  PLANE_FIT,  ///< direction_ is the plane normal
  LINE_FIT,   ///< direction_ is the line direction
};

/** @brief Outcome of matching one feature against the map */
enum class MatchResult : uint8_t
{
  MATCHED,
  OUTSIDE_MAP,     ///< the feature falls outside the allocated nodes
  FEW_NEIGHBOURS,  ///< fewer than min_neighbours_ map points within max_neighbour_dist_
  DEGENERATE,      ///< neighbours too concentrated to define the primitive (see min_extent_)
  TOO_THICK,       ///< neighbours do not lie on a plane/line (absolute or relative thickness above the maximum)
};

/**
 * @brief One feature of the scan associated to a local map primitive
 */
struct GeometricCorrespondence
{
  Point feature_;              ///< Feature in the robot frame (as given to the measurement model)
  Eigen::Vector3f point_;      ///< Centroid of the map neighbours, map frame
  Eigen::Vector3f direction_;  ///< Unit plane normal or line direction, map frame
  float thickness_ = 0.0f;     ///< RMS distance of the map neighbours to the primitive [m]
  PrimitiveType type_ = PrimitiveType::PLANE_FIT;
  FeatureKind kind_ = FeatureKind::PLANAR;

  /**
   * @brief Distance of the feature, transformed by tf (robot to map), to the primitive
   * @return Signed point-to-plane distance for planes, point-to-line distance (>= 0) for lines
   */
  float residual(const Tf& tf) const;
};

/** @brief Configuration of CorrespondenceBuilder */
struct CorrespondenceBuilderConfig
{
  int k_neighbours_ = 5;               ///< Map points used to fit each primitive
  int min_neighbours_ = 3;             ///< Fewer neighbours: no correspondence
  int search_radius_cells_ = 1;        ///< Map cells searched around the feature (see TopologicalMap::forEachCornerNear())
  float max_neighbour_dist_ = 0.5f;    ///< Neighbours farther than this from the feature are ignored [m]
  float min_extent_ = 0.02f;           ///< Minimum spread (std dev) of the neighbours within the plane / along the line [m]
  float max_plane_thickness_ = 0.05f;  ///< Maximum RMS distance of the neighbours to their plane [m]
  float max_line_thickness_ = 0.05f;   ///< Maximum RMS distance of the neighbours to their line [m]
  float max_thickness_ratio_ = 0.5f;   ///< Maximum thickness / spread: rejects compact non-planar clusters (vegetation)
  float agree_angle_deg_ = 10.0f;      ///< checkAssociations(): maximum angle between primitives that agree
  float agree_offset_ = 0.02f;         ///< checkAssociations(): maximum offset between primitives that agree [m]
};

/** @brief Counters of one build() call for one feature kind */
struct CorrespondenceKindStats
{
  size_t queried_ = 0;
  size_t matched_ = 0;
  size_t outside_map_ = 0;
  size_t few_neighbours_ = 0;
  size_t degenerate_ = 0;
  size_t too_thick_ = 0;
  float median_thickness_ = 0.0f;  ///< Over the matched features [m]

  /// Range bands of the per-range counters: horizontal distance of the feature to the robot
  /// [0, 3), [3, 5), [5, 10), [10, 20), >= 20 m
  static constexpr int RANGE_BANDS = 5;
  static int rangeBand(const Point& feature_in_robot);
  size_t queried_by_range_[RANGE_BANDS] = {};
  size_t matched_by_range_[RANGE_BANDS] = {};
  size_t few_neighbours_by_range_[RANGE_BANDS] = {};
  size_t too_thick_by_range_[RANGE_BANDS] = {};
};

/** @brief Counters of one build() call */
struct CorrespondenceBuildStats
{
  CorrespondenceKindStats corners_;
  CorrespondenceKindStats planars_;
  CorrespondenceKindStats ground_;
};

/**
 * @brief Result of checkAssociations(): would particles have chosen the same primitives?
 *
 * For a sample of correspondences built at the reference pose, every particle re-matches the
 * feature with its own pose. A pair (feature, particle) agrees when the particle finds a primitive
 * of the same orientation (within agree_angle_deg_) and position (within agree_offset_) as the
 * reference one. residual_diff_* compare, for each pair where the particle found a primitive, the
 * residual of the particle to the reference primitive with the residual to its own primitive.
 */
struct AssociationCheckStats
{
  size_t features_ = 0;             ///< Sampled correspondences
  size_t pairs_ = 0;                ///< features_ x particles
  size_t agree_ = 0;                ///< Particle found the same primitive
  size_t differ_ = 0;               ///< Particle found a different primitive
  size_t particle_failed_ = 0;      ///< Particle found no valid primitive
  float residual_diff_p50_ = 0.0f;  ///< [m]
  float residual_diff_p95_ = 0.0f;  ///< [m]
  float residual_diff_max_ = 0.0f;  ///< [m]
  size_t pairs_by_kind_[3] = {};    ///< pairs_ per FeatureKind
  size_t agree_by_kind_[3] = {};    ///< agree_ per FeatureKind
  size_t failed_by_kind_[3] = {};   ///< particle_failed_ per FeatureKind
};

/** @brief Robust (Cauchy) cost of a pose given a set of correspondences (Fase 1, F1.3) */
struct RobustCostConfig
{
  float sigma_sensor_ = 0.03f;  ///< Feature position noise [m]; each correspondence uses sqrt(sigma_sensor^2 + thickness^2)
  float kernel_scale_ = 3.0f;   ///< Cauchy scale c, in units of that sigma: quadratic below ~c sigma, logarithmic above
  bool use_corners_ = false;    ///< Include corner (point-to-line) correspondences
};

/**
 * @brief Sum over the correspondences of rho(r_i / sigma_i), rho(u) = c^2 / 2 * log(1 + (u / c)^2)
 *
 * rho(u) ~ u^2 / 2 for small residuals (Gaussian), but grows only logarithmically for large ones,
 * so no single outlier (a moving object, a wrong association) can dominate the cost.
 *
 * @param tf Robot to map transform of the evaluated pose (a particle)
 * @param used Output: number of correspondences included (same for every pose)
 */
float robustCost(const std::vector<GeometricCorrespondence>& correspondences, const Tf& tf, const RobustCostConfig& config, size_t& used);

/**
 * @class CorrespondenceBuilder
 * @brief Finds, for each scan feature, a local plane or line of the map
 */
class CorrespondenceBuilder
{
public:
  explicit CorrespondenceBuilder(const CorrespondenceBuilderConfig& config = CorrespondenceBuilderConfig{});

  /**
   * @brief Match one feature against the map
   * @param map Map to search (read-only queries)
   * @param feature Feature in the robot frame
   * @param kind Feature kind: corners give lines, planars and ground points give planes
   * @param tf Robot to map transform used to place the feature in the map
   * @param out Filled when the result is MatchResult::MATCHED
   */
  MatchResult match(TopologicalMap& map, const Point& feature, FeatureKind kind, const Tf& tf, GeometricCorrespondence& out) const;

  /**
   * @brief Match every feature of a scan at one pose
   * @param out Replaced by the matched correspondences (corners, then planars, then ground)
   * @param stats Optional per-kind counters
   */
  void build(TopologicalMap& map, const Tf& tf, const std::vector<Corner>& corners, const std::vector<Planar>& planars, const std::vector<Point>& ground_points, std::vector<GeometricCorrespondence>& out,
             CorrespondenceBuildStats* stats = nullptr) const;

  /**
   * @brief Re-match a sample of correspondences with every particle's own pose
   * @param correspondences Built at the reference pose
   * @param particles Particles (their transform_ is used)
   * @param max_features Sampled correspondences, evenly spread over the vector
   */
  AssociationCheckStats checkAssociations(TopologicalMap& map, const std::vector<GeometricCorrespondence>& correspondences, const std::vector<Particle>& particles, size_t max_features) const;

  const CorrespondenceBuilderConfig& getConfig() const
  {
    return config_;
  }

private:
  CorrespondenceBuilderConfig config_;
};

}  // namespace vineslam_core
