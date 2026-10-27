/**
 * @file scan_to_map_optimizer.h
 * @brief 6-DoF scan-to-map optimisation with the LeGO-LOAM formulation (v3 step S1)
 *
 * The scan-to-map step of LeGO-LOAM's mapOptimization (T. Shan and B. Englot, IROS 2018; BSD-3
 * code), ported to Eigen with the same cost:
 *  - corners: the 5 nearest map corners, accepted if the 5th is within 1 m and their covariance has
 *    a dominant direction (largest eigenvalue > 3 x the second); point-to-line distance;
 *  - surfaces: the 5 nearest map surface points (5th within 1 m), plane fitted by least squares,
 *    rejected if any of the 5 is more than 0.2 m from it; point-to-plane distance;
 *  - weight s = 1 - 0.9 |d| (corners), s = 1 - 0.9 |d| / sqrt(|x|) (surfaces, |x| the distance of
 *    the transformed point to the map origin, as in LeGO-LOAM); used if s > 0.1, row and residual
 *    both scaled by s;
 *  - Gauss-Newton over 6 DoF, correspondences searched again at every iteration, at most 10
 *    iterations, converged below 0.05 deg and 0.05 cm; degenerate directions (eigenvalues of J^T J
 *    below 100 at the first iteration, Zhang et al. ICRA 2016) kept at the initial guess.
 *
 * The pose is parameterised as R <- exp(w) R, t <- t + v instead of LeGO-LOAM's Euler angles in
 * the LOAM axes: same cost and minimum. lego_port_compat_ reproduces two deviations of the
 * LeGO-LOAM-SR ROS2 port (the reference runs of the benchmarks) from the original: the line
 * direction taken from the first row of the eigenvector matrix (Eigen stores the eigenvectors in
 * columns, OpenCV in rows), and the degeneracy test starting from the largest eigenvalue (Eigen
 * sorts them ascending, OpenCV descending), which in practice disables it.
 */

#pragma once

#include <vineslam_core/algorithms/mapping/kd_tree.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <vector>

namespace vineslam_core
{

/** @brief Configuration of ScanToMapOptimizer (LeGO-LOAM values) */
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
  bool lego_port_compat_ = false;  ///< Reproduce the LeGO-LOAM-SR port (see the file comment)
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
  Eigen::Matrix<float, 6, 1> eigenvalues_ = Eigen::Matrix<float, 6, 1>::Zero();  ///< Of J^T J at the first iteration, ascending
  float time_ms_ = 0.0f;
};

/**
 * @class ScanToMapOptimizer
 * @brief LeGO-LOAM scan-to-map Gauss-Newton (see the file comment)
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
  };

  void cornerRows(const std::vector<Eigen::Vector3f>& corners, const Eigen::Isometry3f& pose, const KdTree3& map, std::vector<Row>& rows) const;
  void surfaceRows(const std::vector<Eigen::Vector3f>& surfaces, const Eigen::Isometry3f& pose, const KdTree3& map, std::vector<Row>& rows) const;

  ScanToMapConfig config_;
};

}  // namespace vineslam_core
