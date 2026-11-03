/**
 * @file scan_to_map_optimizer.h
 * @brief 6-DoF scan-to-map optimisation (v3 step S1)
 *
 * Derived from the scan-to-map step of LeGO-LOAM's mapOptimization (T. Shan and B. Englot, IROS
 * 2018; Copyright (c) 2018, Tixiao Shan, BSD-3-Clause), ported to Eigen with the same cost:
 *  - corners: the 5 nearest map corners, accepted if the 5th is within 1 m and their covariance has
 *    a dominant direction (largest eigenvalue > 3 x the second); point-to-line distance;
 *  - surfaces: the 5 nearest map surface points (5th within 1 m), plane fitted by least squares,
 *    rejected if any of the 5 is more than 0.2 m from it; point-to-plane distance;
 *  - weight s = 1 - 0.9 |d| (corners), s = 1 - 0.9 |d| / sqrt(|x|) (surfaces, |x| the distance of
 *    the transformed point to the map origin); used if s > 0.1, row and residual
 *    both scaled by s;
 *  - Gauss-Newton over 6 DoF, correspondences searched again at every iteration, at most 10
 *    iterations, converged below 0.05 deg and 0.05 cm; degenerate directions (eigenvalues of J^T J
 *    below 100 at the first iteration, Zhang et al. ICRA 2016) kept at the initial guess.
 *
 * The pose is parameterised as R <- exp(w) R, t <- t + v instead of Euler angles in
 * the original's axes: same cost and minimum. Two details follow the validated reference implementation
 * rather than the textbook method (results validated with them, see the v3 parity benchmarks): the
 * line direction is the first row of the eigenvector matrix instead of the eigenvector of the
 * largest eigenvalue, and the degeneracy test starts from the largest eigenvalue, which in
 * practice never flags a direction (degenerate_ is then false).
 */

#pragma once

#include <vineslam_core/algorithms/mapping/kd_tree.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <vector>

namespace vineslam_core
{

/** @brief Configuration of ScanToMapOptimizer (validated values) */
struct ScanToMapConfig
{
  size_t neighbours_ = 5;               ///< Map points per correspondence
  float max_neighbour_sq_dist_ = 1.0f;  ///< Squared distance of the farthest neighbour [m^2]
  float line_eigen_ratio_ = 3.0f;       ///< Largest / second eigenvalue of a corner neighbourhood
  float plane_max_dist_ = 0.2f;         ///< Maximum distance of the neighbours to their plane [m]
  float min_weight_ = 0.1f;             ///< Correspondences with a lower weight s are dropped
  size_t min_correspondences_ = 50;     ///< Fewer: no update at that iteration
  size_t min_map_corners_ = 11;         ///< Smaller maps: no optimisation (pose = guess)
  size_t min_map_surfaces_ = 101;
  int iterations_ = 10;
  float converged_rotation_deg_ = 0.05f;  ///< Update below this and converged_translation_cm_: stop
  float converged_translation_cm_ = 0.05f;
  float degeneracy_eigen_threshold_ = 100.0f;
};

/** @brief Outcome of one ScanToMapOptimizer::optimize() call */
struct ScanToMapResult
{
  Eigen::Isometry3f pose_ = Eigen::Isometry3f::Identity();  ///< Robot (LiDAR) to map
  bool optimised_ = false;                                  ///< false: map too small, pose_ is the guess
  bool converged_ = false;
  bool degenerate_ = false;  ///< Some directions were kept at the guess
  int iterations_ = 0;
  size_t corner_correspondences_ = 0;  ///< At the last iteration
  size_t surface_correspondences_ = 0;
  size_t scan_corners_ = 0;  ///< Scan features given (correspondences / these = overlap with the map)
  size_t scan_surfaces_ = 0;
  float corner_residual_ = 0.0f;                                                 ///< Mean point-to-line distance of the correspondences at the last iteration [m] (unweighted)
  float surface_residual_ = 0.0f;                                                ///< Mean point-to-plane distance of the correspondences at the last iteration [m] (unweighted)
  Eigen::Matrix<float, 6, 1> eigenvalues_ = Eigen::Matrix<float, 6, 1>::Zero();  ///< Of J^T J at the first iteration, ascending
  /// J^T J of the last iteration with an update, over (w, v): R <- exp(w) R, t <- t + v (map frame); zero if none
  Eigen::Matrix<float, 6, 6> information_ = Eigen::Matrix<float, 6, 6>::Zero();
  float residual_variance_ = 0.0f;  ///< Sum of the squared weighted residuals / (rows - 6) at that iteration [m^2]
  float time_ms_ = 0.0f;
};

/**
 * @class ScanToMapOptimizer
 * @brief Scan-to-map Gauss-Newton (see the file comment)
 */
class ScanToMapOptimizer
{
public:
  explicit ScanToMapOptimizer(const ScanToMapConfig& config = ScanToMapConfig());

  /**
   * @param corners Corner features of the scan, robot frame
   * @param surfaces Surface features of the scan, robot frame
   * @param guess Initial robot-to-map pose
   * @param corner_map Map corners, map frame
   * @param surface_map Map surface points, map frame
   */
  ScanToMapResult optimize(const std::vector<Eigen::Vector3f>& corners, const std::vector<Eigen::Vector3f>& surfaces, const Eigen::Isometry3f& guess, const KdTree3& corner_map, const KdTree3& surface_map) const;

  const ScanToMapConfig& config() const
  {
    return config_;
  }

private:
  /// One correspondence: the scan point (robot frame) and the weighted gradient / residual
  struct Row
  {
    Eigen::Vector3f point_;
    Eigen::Vector3f coeff_;  ///< s * unit gradient of the distance w.r.t. the transformed point
    float residual_;         ///< s * distance
    float distance_;         ///< |distance| (unweighted, for the result's residuals only)
  };

  void cornerRows(const std::vector<Eigen::Vector3f>& corners, const Eigen::Isometry3f& pose, const KdTree3& map, std::vector<Row>& rows) const;
  void surfaceRows(const std::vector<Eigen::Vector3f>& surfaces, const Eigen::Isometry3f& pose, const KdTree3& map, std::vector<Row>& rows) const;

  ScanToMapConfig config_;
};

}  // namespace vineslam_core
