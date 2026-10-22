/**
 * @file pose_refiner.h
 * @brief Local Gauss-Newton point-to-plane refinement of the particle filter estimate (Fase 1, F1.5)
 *
 * The particle filter gives a robust but coarse estimate: its precision is limited by the spread
 * of the particle set and the deliberately soft (tempered) weights. PoseRefiner starts from the
 * dominant cluster of the particles and runs a few Gauss-Newton iterations on x, y and yaw against
 * the scan-to-map planes of the CorrespondenceBuilder (re-associated at every iteration), with the
 * same Cauchy kernel as the point-to-plane likelihood (IRLS). Roll, pitch and z are kept fixed.
 *
 * The optimised degrees of freedom are configurable (PoseRefinerConfig::dofs_): with z, roll and
 * pitch against the ground planes only (min_normal_z_) it is the ground observation of step G1,
 * the complement of the x/y/yaw refinement (as the two steps of LeGO-LOAM).
 *
 * Directions the scan does not constrain (typically translation along a vine row, where all walls
 * are parallel to it) are detected from the eigenvalues of the Gauss-Newton Hessian and left at
 * the particle filter value (solution remapping, Zhang et al., ICRA 2016). The result is accepted
 * only when the correction is small, enough correspondences were used and the cost decreased;
 * otherwise the dominant cluster pose is kept. Particles are never modified.
 */

#pragma once

#include <vineslam_core/algorithms/localization/measurement_models/correspondence_builder.h>
#include <vineslam_core/algorithms/localization/particle.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/maps/topological_map.h>

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace vineslam_core
{

/** @brief Degrees of freedom of a pose, in the order used by PoseRefinerConfig::dofs_ */
enum PoseDof : int
{
  DOF_X = 0,
  DOF_Y = 1,
  DOF_Z = 2,
  DOF_ROLL = 3,
  DOF_PITCH = 4,
  DOF_YAW = 5,
};

/** @brief Configuration of PoseRefiner */
struct PoseRefinerConfig
{
  std::array<bool, 6> dofs_ = { true, true, false, false, false, true };  ///< Optimised DoFs (PoseDof order); the others stay at the initial value
  float min_normal_z_ = 0.0f;                                             ///< Only planes with |normal z| at least this (e.g. cos 20 deg: ground only); 0 = all planes
  int iterations_ = 3;                                                    ///< Gauss-Newton iterations (stops earlier when the step is negligible)
  float cluster_radius_xy_ = 0.3f;                                        ///< Dominant cluster: particles within this x/y distance... [m]
  float cluster_radius_yaw_ = 0.0524f;                                    ///< ...and this yaw difference of the densest particle [rad] (3 deg)
  float max_correction_xy_ = 0.15f;                                       ///< Larger corrections are rejected [m]
  float max_correction_yaw_ = 0.0262f;                                    ///< Larger corrections are rejected [rad] (1.5 deg)
  float max_correction_z_ = 0.3f;                                         ///< Larger corrections are rejected [m]
  float max_correction_tilt_ = 0.0524f;                                   ///< Larger roll or pitch corrections are rejected [rad] (3 deg)
  size_t min_used_ = 30;                                                  ///< Fewer plane correspondences: rejected
  float effective_features_ = 10.0f;                                      ///< Same tempering as the point-to-plane likelihood, scales the covariance
  float degeneracy_max_std_ = 0.15f;                                      ///< A direction whose (tempered) std dev exceeds this is degenerate: no better than the correction gate [m]
  float angle_length_ = 10.0f;                                            ///< Lever arm converting angles to metres for the degeneracy test [m]
  RobustCostConfig robust_cost_;                                          ///< Noise and kernel (corners are never used: planes only)
};

/** @brief Why a refinement was accepted or not */
enum class RefineOutcome : uint8_t
{
  ACCEPTED = 0,
  FEW_CORRESPONDENCES = 1,  ///< Fewer than min_used_ planes at some iteration
  ALL_DEGENERATE = 2,       ///< No direction constrained by the scan
  TOO_LARGE = 3,            ///< Correction above one of the max_correction_* gates
  COST_INCREASED = 4,       ///< Robust cost at the refined pose not below the initial one
};

/** @brief Result of PoseRefiner::refine() */
struct RefineResult
{
  RefineOutcome outcome_ = RefineOutcome::FEW_CORRESPONDENCES;
  Pose initial_pose_;                                                           ///< Dominant cluster pose (or the given initial pose)
  Pose pose_;                                                                   ///< Refined pose when accepted, initial_pose_ otherwise
  float dx_ = 0.0f;                                                             ///< Correction in the map frame [m]
  float dy_ = 0.0f;                                                             ///< [m]
  float dyaw_ = 0.0f;                                                           ///< [rad]
  float dz_ = 0.0f;                                                             ///< [m]
  float droll_ = 0.0f;                                                          ///< [rad]
  float dpitch_ = 0.0f;                                                         ///< [rad]
  int iterations_ = 0;                                                          ///< Iterations run
  size_t used_ = 0;                                                             ///< Plane correspondences at the last iteration
  int degenerate_dirs_ = 0;                                                     ///< Directions left at the initial value (0..number of optimised DoFs)
  Eigen::Matrix<float, 6, 1> std_ = Eigen::Matrix<float, 6, 1>::Zero();         ///< Tempered std dev along the eigenvectors, ascending; first (number of optimised DoFs) entries [m, angles scaled by angle_length_]
  float weak_dir_heading_ = 0.0f;                                               ///< With x and y optimised: angle between the x/y part of the least constrained direction and the robot heading [rad, 0..pi/2]
  float initial_cost_ = 0.0f;                                                   ///< Robust cost at the initial pose (last correspondences)
  float final_cost_ = 0.0f;                                                     ///< Robust cost at the refined pose (last correspondences)
  Eigen::Matrix<float, 6, 6> covariance_ = Eigen::Matrix<float, 6, 6>::Zero();  ///< PoseDof order; tempered inverse Hessian on the constrained directions (zero for the others)
  float time_ms_ = 0.0f;
};

/**
 * @class PoseRefiner
 * @brief Gauss-Newton refinement of selected DoFs of a pose against the map planes
 */
class PoseRefiner
{
public:
  explicit PoseRefiner(const PoseRefinerConfig& config = PoseRefinerConfig{}, const CorrespondenceBuilderConfig& correspondences = CorrespondenceBuilderConfig{});

  /**
   * @brief Weighted mean of the densest cluster of particles
   *
   * The densest particle is the one with the largest weight within the cluster radii around it
   * (works with uniform weights after resampling); the cluster is its neighbourhood. Roll, pitch
   * and z are the weighted means of the cluster too.
   *
   * @param mass_fraction Output: weight of the cluster as a fraction of the total
   */
  Pose dominantClusterPose(const std::vector<Particle>& particles, float& mass_fraction) const;

  /**
   * @brief Refine x, y and yaw of initial_pose against the map planes
   * @param map Map to search (read-only queries)
   * @param planars Planar features in the robot frame
   * @param ground_points Ground points in the robot frame
   */
  RefineResult refine(TopologicalMap& map, const Pose& initial_pose, const std::vector<Planar>& planars, const std::vector<Point>& ground_points) const;

  const PoseRefinerConfig& getConfig() const
  {
    return config_;
  }

private:
  PoseRefinerConfig config_;
  CorrespondenceBuilder builder_;
};

}  // namespace vineslam_core
