#pragma once

#include <vineslam_core/algorithms/odometry/feature_matcher.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <Eigen/Dense>
#include <vector>

namespace vineslam_core
{

/**
 * @brief Configuration for scan-to-scan optimization
 */
struct ScanOptimizerConfig
{
  int max_iterations_ = 30;                           ///< Maximum optimization iterations
  float convergence_threshold_translation_ = 0.001f;  ///< Convergence threshold for translation (meters)
  float convergence_threshold_rotation_ = 0.001f;     ///< Convergence threshold for rotation (radians)

  float degeneracy_eigenvalue_threshold_ = 10.0f;  ///< Eigenvalue threshold for degeneracy detection

  float huber_threshold_ = 0.05f;  ///< Huber loss threshold for robust estimation
  bool use_huber_loss_ = true;     ///< Enable Huber loss for outlier rejection

  float corner_weight_ = 1.0f;  ///< Weight for corner residuals
  float planar_weight_ = 1.0f;  ///< Weight for planar residuals
};

/**
 * @brief Scan-to-scan optimizer using Gauss-Newton method
 *
 * Optimizes the 6DOF transformation between two consecutive LiDAR scans
 * using feature correspondences. The optimization minimizes:
 * - Point-to-line distance for corner features
 * - Point-to-plane distance for planar features
 *
 * Includes degeneracy detection and handling similar
 */
class ScanOptimizer
{
public:
  /**
   * @brief Constructor with configuration
   * @param config Optimizer configuration
   */
  explicit ScanOptimizer(const ScanOptimizerConfig& config);

  /**
   * @brief Optimize transformation using feature correspondences
   *
   * Performs iterative Gauss-Newton optimization to find the transformation
   * that minimizes the sum of squared residuals from feature correspondences.
   *
   * @param corner_corresp Corner feature correspondences
   * @param planar_corresp Planar feature correspondences
   * @param transform Input: initial guess, Output: optimized transform
   * @param is_degenerate Output: whether degeneracy was detected
   * @return True if optimization succeeded
   */
  bool optimize(const std::vector<CornerCorrespondence>& corner_corresp, const std::vector<PlanarCorrespondence>& planar_corresp, Pose& transform, bool& is_degenerate);
  bool optimizeSurfFeatures(const std::vector<PlanarCorrespondence>& planar_corresp, float transformCur[6], int iterCount);
  bool optimizeCornerFeatures(const std::vector<CornerCorrespondence>& corner_corresp, float transformCur[6], int iterCount);

  /**
   * @brief Perform single optimization iteration
   *
   * Builds and solves the linear system for one Gauss-Newton iteration.
   *
   * @param corner_corresp Corner correspondences
   * @param planar_corresp Planar correspondences
   * @param transform Current transformation estimate
   * @param iteration Current iteration number
   * @return True if iteration succeeded
   */
  bool optimizeIteration(const std::vector<CornerCorrespondence>& corner_corresp, const std::vector<PlanarCorrespondence>& planar_corresp, Pose& transform, int iteration);

  /**
   * @brief Update configuration
   * @param config New configuration
   */
  void updateConfig(const ScanOptimizerConfig& config);

  /**
   * @brief Get current configuration
   */
  ScanOptimizerConfig getConfig() const
  {
    return config_;
  }

  /**
   * @brief Get optimization statistics
   */
  struct Stats
  {
    int total_iterations_ = 0;
    int successful_optimizations_ = 0;
    int degenerate_cases_ = 0;
    float avg_final_residual_ = 0.0f;
  };
  Stats getStats() const
  {
    return stats_;
  }

private:
  ScanOptimizerConfig config_;
  Stats stats_;

  Eigen::MatrixXf degeneracy_matrix_;  ///< Matrix for degeneracy handling
  bool degeneracy_detected_;           ///< Whether degeneracy was detected in current optimization

  /**
   * @brief Build linear system
   *
   * Constructs the least squares system Ax = b for scan matching optimization
   * using proper analytical Jacobians that account for rotation composition.
   *
   * @param corner_corresp Corner feature correspondences
   * @param planar_corresp Planar feature correspondences
   * @param current_delta Current delta pose estimate
   * @param A Output Jacobian matrix (n x 6)
   * @param b Output residual vector (n x 1)
   * @return True if system was built successfully
   */
  bool buildLinearSystem(const std::vector<CornerCorrespondence>& corner_corresp, const std::vector<PlanarCorrespondence>& planar_corresp, const Pose& current_delta, Eigen::MatrixXf& A, Eigen::VectorXf& b);

  /**
   * @brief Compose two poses using transformation matrices
   *
   * Composes two poses by converting them to transformation matrices,
   * multiplying them, and converting back to pose representation.
   * Result = p1 * p2 (applies p2 after p1)
   *
   * @param p1 First pose (base transform)
   * @param p2 Second pose (incremental transform)
   * @return Composed pose
   */
  Pose composePoses(const Pose& p1, const Pose& p2) const;

  /**
   * @brief Compute residual and Jacobian for edge (corner) feature
   *
   * Uses LeGO-LOAM style point-to-line distance with first-order rotation approximation.
   * Suitable for small inter-frame motions.
   *
   * @param corresp Corner correspondence
   * @param transform Current 6-DOF transform estimate [tx,ty,tz,rx,ry,rz]
   * @param jacobian Output Jacobian row (1x6)
   * @param residual Output residual value
   * @return True if computation succeeded
   */
  bool computeEdgeResidualAndJacobian(const CornerCorrespondence& corresp, const float transform[6], Eigen::RowVectorXf& jacobian, float& residual);

  /**
   * @brief Compute residual and Jacobian for planar feature
   *
   * Uses LeGO-LOAM style point-to-plane distance with first-order rotation approximation.
   *
   * @param corresp Planar correspondence
   * @param transform Current 6-DOF transform estimate [tx,ty,tz,rx,ry,rz]
   * @param jacobian Output Jacobian row (1x6)
   * @param residual Output residual value
   * @return True if computation succeeded
   */
  bool computePlaneResidualAndJacobian(const PlanarCorrespondence& corresp, const float transform[6], Eigen::RowVectorXf& jacobian, float& residual);

  /**
   * @brief Check for degeneracy in the system
   *
   * Analyzes the eigenvalues of A^T * A to detect degenerate directions
   * (e.g., long corridors, planar environments). Constructs a projection
   * matrix to handle degeneracy.
   *
   * @param AtA Normal matrix A^T * A (6 x 6)
   * @param degeneracy_matrix Output projection matrix for degeneracy handling
   * @return True if degeneracy detected
   */
  bool checkDegeneracy(const Eigen::MatrixXf& AtA, Eigen::MatrixXf& degeneracy_matrix);

  /**
   * @brief Solve linear system Ax = b
   *
   * Solves the normal equations (A^T * A)x = A^T * b using QR decomposition.
   * If degeneracy is detected, applies projection matrix.
   *
   * @param A Jacobian matrix
   * @param b Residual vector
   * @param x Output solution vector (6 x 1: [roll, pitch, yaw, x, y, z])
   * @param is_degenerate Whether to apply degeneracy handling
   * @return True if solution found
   */
  bool solveLinearSystem(const Eigen::MatrixXf& A, const Eigen::VectorXf& b, Eigen::VectorXf& x, bool is_degenerate);

  /**
   * @brief Check if optimization has converged
   *
   * Checks whether the update step is below convergence thresholds.
   *
   * @param delta Update vector [roll, pitch, yaw, x, y, z]
   * @return True if converged
   */
  bool hasConverged(const Eigen::VectorXf& delta) const;

  /**
   * @brief Apply Huber loss weighting
   *
   * Applies robust weighting to reduce influence of outliers.
   *
   * @param residual Input residual
   * @return Weighted residual
   */
  float applyHuberLoss(float residual) const;

  /**
   * @brief Transform point by current pose estimate
   *
   * @param pt Point to transform
   * @param transform Transformation pose
   * @return Transformed point
   */
  Point transformPoint(const Point& pt, const Pose& transform) const;
};

}  // namespace vineslam_core
