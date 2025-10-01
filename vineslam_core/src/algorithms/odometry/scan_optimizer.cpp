#include <vineslam_core/algorithms/odometry/scan_optimizer.h>

#include <cmath>
#include <iostream>

namespace vineslam_core
{

ScanOptimizer::ScanOptimizer(const ScanOptimizerConfig& config) : config_(config), stats_(), degeneracy_matrix_(Eigen::MatrixXf::Identity(6, 6)), degeneracy_detected_(false)
{
}

bool ScanOptimizer::optimize(const std::vector<CornerCorrespondence>& corner_corresp, const std::vector<PlanarCorrespondence>& planar_corresp, Pose& transform, bool& is_degenerate)
{
  degeneracy_detected_ = false;
  is_degenerate = false;

  if (corner_corresp.size() < 2 && planar_corresp.size() < 3)
  {
    std::cout << "[ScanOptimizer] Insufficient correspondences" << std::endl;
    return false;
  }

  // LeGO-LOAM style: Start from input estimate (constant velocity)
  float transformCur[6] = { transform.R_, transform.P_, transform.Y_, transform.x_, transform.y_, transform.z_ };

  bool converged = false;

  // LeGO-LOAM: Two-step optimization
  for (int iter = 0; iter < config_.max_iterations_; ++iter)
  {
    stats_.total_iterations_++;

    // Step 1: Optimize using planar features (surf)
    // Estimates: rx (roll), rz (yaw), ty (y-translation)
    bool surf_converged = false;
    if (planar_corresp.size() >= 3)
    {
      surf_converged = optimizeSurfFeatures(planar_corresp, transformCur, iter);
    }

    // Step 2: Optimize using corner features (edge)
    // Estimates: ry (pitch), tx (x-translation), tz (z-translation)
    bool corner_converged = false;
    if (corner_corresp.size() >= 2)
    {
      corner_converged = optimizeCornerFeatures(corner_corresp, transformCur, iter);
    }

    // Check overall convergence
    if (surf_converged && corner_converged)
    {
      converged = true;
      break;
    }
  }

  // Normalize angles
  transformCur[0] = std::atan2(std::sin(transformCur[0]), std::cos(transformCur[0]));
  transformCur[1] = std::atan2(std::sin(transformCur[1]), std::cos(transformCur[1]));
  transformCur[2] = std::atan2(std::sin(transformCur[2]), std::cos(transformCur[2]));

  // Validate result
  float trans_norm = std::sqrt(transformCur[3] * transformCur[3] + transformCur[4] * transformCur[4] + transformCur[5] * transformCur[5]);
  float roll_abs = std::abs(transformCur[0]);
  float pitch_abs = std::abs(transformCur[1]);
  float yaw_abs = std::abs(transformCur[2]);

  bool translation_ok = trans_norm < 0.5f;
  bool roll_ok = roll_abs < 0.15f;    // ±8.6 degrees
  bool pitch_ok = pitch_abs < 0.15f;  // ±8.6 degrees
  bool yaw_ok = yaw_abs < 0.5f;       // ±28.6 degrees

  if (!translation_ok || !roll_ok || !pitch_ok || !yaw_ok)
  {
    std::cout << "[ScanOptimizer] Unreasonable result:" << std::endl;
    std::cout << "  Translation: " << trans_norm << " m (limit: 0.5m)" << std::endl;
    std::cout << "  Roll: " << roll_abs * 180.0 / M_PI << " deg" << std::endl;
    std::cout << "  Pitch: " << pitch_abs * 180.0 / M_PI << " deg" << std::endl;
    std::cout << "  Yaw: " << yaw_abs * 180.0 / M_PI << " deg" << std::endl;
    std::cout << "  Using input estimate" << std::endl;
    return false;
  }

  // Apply optimized transform
  transform.R_ = transformCur[0];
  transform.P_ = transformCur[1];
  transform.Y_ = transformCur[2];
  transform.x_ = transformCur[3];
  transform.y_ = transformCur[4];
  transform.z_ = transformCur[5];

  if (converged)
  {
    stats_.successful_optimizations_++;
  }

  return true;
}

bool ScanOptimizer::optimizeSurfFeatures(const std::vector<PlanarCorrespondence>& planar_corresp, float transformCur[6], int iterCount)
{
  int pointSelNum = planar_corresp.size();

  // Setup least-squares matrices (3x3 system)
  Eigen::MatrixXf matA(pointSelNum, 3);
  Eigen::VectorXf matB(pointSelNum);
  Eigen::Matrix3f matAtA;
  Eigen::Vector3f matAtB;
  Eigen::Vector3f matX;

  // Precompute sin/cos
  float srx = std::sin(transformCur[0]), crx = std::cos(transformCur[0]);
  float sry = std::sin(transformCur[1]), cry = std::cos(transformCur[1]);
  float srz = std::sin(transformCur[2]), crz = std::cos(transformCur[2]);
  float tx = transformCur[3], ty = transformCur[4], tz = transformCur[5];

  // Precomputed Jacobian terms (from LeGO-LOAM)
  float a1 = crx * sry * srz;
  float a2 = crx * crz * sry;
  float a3 = srx * sry;
  float a4 = tx * a1 - ty * a2 - tz * a3;

  float a5 = srx * srz;
  float a6 = crz * srx;
  float a7 = ty * a6 - tz * crx - tx * a5;

  float a8 = crx * cry * srz;
  float a9 = crx * cry * crz;
  float a10 = cry * srx;
  float a11 = tz * a10 + ty * a9 - tx * a8;

  float b1 = -crz * sry - cry * srx * srz;
  float b2 = cry * crz * srx - sry * srz;
  float b5 = cry * crz - srx * sry * srz;
  float b6 = cry * srz + crz * srx * sry;

  float c1 = -b6;
  float c2 = b5;
  float c3 = tx * b6 - ty * b5;
  float c4 = -crx * crz;
  float c5 = crx * srz;
  float c6 = ty * c5 + tx * -c4;
  float c7 = b2;
  float c8 = -b1;
  float c9 = tx * -b2 - ty * -b1;

  // Fill matrices
  for (int i = 0; i < pointSelNum; i++)
  {
    const Point& pointOri = planar_corresp[i].current_point_.pos_;
    const Point& pp1 = planar_corresp[i].previous_point1_.pos_;
    const Point& pp2 = planar_corresp[i].previous_point2_.pos_;
    const Point& pp3 = planar_corresp[i].previous_point3_.pos_;

    // Compute plane normal
    float v1x = pp2.x_ - pp1.x_;
    float v1y = pp2.y_ - pp1.y_;
    float v1z = pp2.z_ - pp1.z_;

    float v2x = pp3.x_ - pp1.x_;
    float v2y = pp3.y_ - pp1.y_;
    float v2z = pp3.z_ - pp1.z_;

    float nx = v1y * v2z - v1z * v2y;
    float ny = v1z * v2x - v1x * v2z;
    float nz = v1x * v2y - v1y * v2x;

    float norm = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (norm < 1e-6f)
      continue;

    nx /= norm;
    ny /= norm;
    nz /= norm;

    // Transform current point
    float x = pointOri.x_;
    float y = pointOri.y_;
    float z = pointOri.z_;

    // Jacobian w.r.t roll (rx)
    float arx = (-a1 * x + a2 * y + a3 * z + a4) * nx + (a5 * x - a6 * y + crx * z + a7) * ny + (a8 * x - a9 * y - a10 * z + a11) * nz;

    // Jacobian w.r.t yaw (rz)
    float arz = (c1 * x + c2 * y + c3) * nx + (c4 * x - c5 * y + c6) * ny + (c7 * x + c8 * y + c9) * nz;

    // Jacobian w.r.t ty
    float aty = -b6 * nx + c4 * ny + b2 * nz;

    // Compute residual (point-to-plane distance)
    float d2 = planar_corresp[i].distance_;

    matA(i, 0) = arx;
    matA(i, 1) = arz;
    matA(i, 2) = aty;
    matB(i) = -0.05f * d2;

    // Apply Huber loss if enabled
    if (config_.use_huber_loss_)
    {
      float weight = applyHuberLoss(d2);
      matA.row(i) *= weight;
      matB(i) *= weight;
    }
  }

  // Solve least-squares
  matAtA = matA.transpose() * matA;
  matAtB = matA.transpose() * matB;

  // Add regularization
  matAtA += 0.01f * Eigen::Matrix3f::Identity();

  matX = matAtA.ldlt().solve(matAtB);

  if (matX.hasNaN())
  {
    std::cout << "[ScanOptimizer] NaN in surf solution" << std::endl;
    return false;
  }

  // Check degeneracy on first iteration
  if (iterCount == 0)
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> esolver(matAtA);
    Eigen::Vector3f eigenvalues = esolver.eigenvalues();

    degeneracy_detected_ = false;
    float eignThre = config_.degeneracy_eigenvalue_threshold_;

    for (int i = 0; i < 3; i++)
    {
      if (eigenvalues(i) < eignThre)
      {
        degeneracy_detected_ = true;
        // Zero out corresponding component
        matX(i) = 0;
      }
    }
  }

  // Apply delta with damping
  float damping = (iterCount < 3) ? 0.5f : 1.0f;
  transformCur[0] += damping * matX(0);  // roll
  transformCur[2] += damping * matX(1);  // yaw
  transformCur[4] += damping * matX(2);  // ty

  // Check convergence
  float deltaR = std::sqrt(std::pow(matX(0) * 180.0f / M_PI, 2) + std::pow(matX(1) * 180.0f / M_PI, 2));
  float deltaT = std::abs(matX(2) * 100.0f);  // cm

  return (deltaR < 0.1f && deltaT < 0.1f);
}

bool ScanOptimizer::optimizeCornerFeatures(const std::vector<CornerCorrespondence>& corner_corresp, float transformCur[6], int iterCount)
{
  int pointSelNum = corner_corresp.size();

  // Setup least-squares matrices (3x3 system)
  Eigen::MatrixXf matA(pointSelNum, 3);
  Eigen::VectorXf matB(pointSelNum);
  Eigen::Matrix3f matAtA;
  Eigen::Vector3f matAtB;
  Eigen::Vector3f matX;

  // Precompute sin/cos
  float srx = std::sin(transformCur[0]), crx = std::cos(transformCur[0]);
  float sry = std::sin(transformCur[1]), cry = std::cos(transformCur[1]);
  float srz = std::sin(transformCur[2]), crz = std::cos(transformCur[2]);
  float tx = transformCur[3], ty = transformCur[4], tz = transformCur[5];

  // Precomputed Jacobian terms (from LeGO-LOAM)
  float b1 = -crz * sry - cry * srx * srz;
  float b2 = cry * crz * srx - sry * srz;
  float b3 = crx * cry;
  float b4 = tx * -b1 + ty * -b2 + tz * b3;
  float b5 = cry * crz - srx * sry * srz;
  float b6 = cry * srz + crz * srx * sry;
  float b7 = crx * sry;
  float b8 = tz * b7 - ty * b6 - tx * b5;

  float c5 = crx * srz;

  // Fill matrices
  for (int i = 0; i < pointSelNum; i++)
  {
    const Point& pointOri = corner_corresp[i].current_point_.pos_;
    const Point& lp1 = corner_corresp[i].previous_point1_.pos_;
    const Point& lp2 = corner_corresp[i].previous_point2_.pos_;

    // Line direction
    float ldx = lp2.x_ - lp1.x_;
    float ldy = lp2.y_ - lp1.y_;
    float ldz = lp2.z_ - lp1.z_;

    float line_length = std::sqrt(ldx * ldx + ldy * ldy + ldz * ldz);
    if (line_length < 1e-6f)
      continue;

    ldx /= line_length;
    ldy /= line_length;
    ldz /= line_length;

    float x = pointOri.x_;
    float y = pointOri.y_;
    float z = pointOri.z_;

    // Jacobian w.r.t pitch (ry)
    float ary = (b1 * x + b2 * y - b3 * z + b4) * ldx + (b5 * x + b6 * y - b7 * z + b8) * ldz;

    // Jacobian w.r.t tx
    float atx = -b5 * ldx + c5 * ldy + b1 * ldz;

    // Jacobian w.r.t tz
    float atz = b7 * ldx - srx * ldy - b3 * ldz;

    // Residual (point-to-line distance)
    float d2 = corner_corresp[i].distance_;

    matA(i, 0) = ary;
    matA(i, 1) = atx;
    matA(i, 2) = atz;
    matB(i) = -0.05f * d2;

    // Apply Huber loss if enabled
    if (config_.use_huber_loss_)
    {
      float weight = applyHuberLoss(d2);
      matA.row(i) *= weight;
      matB(i) *= weight;
    }
  }

  // Solve least-squares
  matAtA = matA.transpose() * matA;
  matAtB = matA.transpose() * matB;

  // Add regularization
  matAtA += 0.01f * Eigen::Matrix3f::Identity();

  matX = matAtA.ldlt().solve(matAtB);

  if (matX.hasNaN())
  {
    std::cout << "[ScanOptimizer] NaN in corner solution" << std::endl;
    return false;
  }

  // Check degeneracy on first iteration
  if (iterCount == 0)
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> esolver(matAtA);
    Eigen::Vector3f eigenvalues = esolver.eigenvalues();

    degeneracy_detected_ = false;
    float eignThre = config_.degeneracy_eigenvalue_threshold_;

    for (int i = 0; i < 3; i++)
    {
      if (eigenvalues(i) < eignThre)
      {
        degeneracy_detected_ = true;
        // Zero out corresponding component
        matX(i) = 0;
      }
    }
  }

  // Apply delta with damping
  float damping = (iterCount < 3) ? 0.5f : 1.0f;
  transformCur[1] += damping * matX(0);  // pitch
  transformCur[3] += damping * matX(1);  // tx
  transformCur[5] += damping * matX(2);  // tz

  // Check convergence
  float deltaR = std::abs(matX(0) * 180.0f / M_PI);
  float deltaT = std::sqrt(std::pow(matX(1) * 100.0f, 2) + std::pow(matX(2) * 100.0f, 2));

  return (deltaR < 0.1f && deltaT < 0.1f);
}

bool ScanOptimizer::computeEdgeResidualAndJacobian(const CornerCorrespondence& corresp, const float transform[6], Eigen::RowVectorXf& jacobian, float& residual)
{
  // This function is no longer used - kept for compatibility
  return false;
}

bool ScanOptimizer::computePlaneResidualAndJacobian(const PlanarCorrespondence& corresp, const float transform[6], Eigen::RowVectorXf& jacobian, float& residual)
{
  // This function is no longer used - kept for compatibility
  return false;
}

void ScanOptimizer::updateConfig(const ScanOptimizerConfig& config)
{
  config_ = config;
}

bool ScanOptimizer::checkDegeneracy(const Eigen::MatrixXf& AtA, Eigen::MatrixXf& degeneracy_matrix)
{
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXf> eigen_solver(AtA);
  if (eigen_solver.info() != Eigen::Success)
    return false;

  Eigen::VectorXf eigenvalues = eigen_solver.eigenvalues();
  Eigen::MatrixXf eigenvectors = eigen_solver.eigenvectors();

  bool is_degenerate = false;
  Eigen::MatrixXf V2 = eigenvectors;

  for (int i = 0; i < 6; ++i)
  {
    if (eigenvalues(i) < config_.degeneracy_eigenvalue_threshold_)
    {
      V2.col(i).setZero();
      is_degenerate = true;
    }
  }

  if (is_degenerate)
  {
    degeneracy_matrix = eigenvectors * V2.transpose() * eigenvectors.inverse();
  }
  else
  {
    degeneracy_matrix = Eigen::MatrixXf::Identity(6, 6);
  }

  return is_degenerate;
}

bool ScanOptimizer::solveLinearSystem(const Eigen::MatrixXf& A, const Eigen::VectorXf& b, Eigen::VectorXf& x, bool is_degenerate)
{
  Eigen::MatrixXf AtA = A.transpose() * A;
  Eigen::VectorXf Atb = A.transpose() * b;

  AtA += 0.01f * Eigen::MatrixXf::Identity(6, 6);

  x = AtA.ldlt().solve(Atb);

  return !x.hasNaN();
}

bool ScanOptimizer::hasConverged(const Eigen::VectorXf& delta) const
{
  return delta.norm() < 0.001f;
}

float ScanOptimizer::applyHuberLoss(float residual) const
{
  float abs_residual = std::abs(residual);
  if (abs_residual <= config_.huber_threshold_)
  {
    return 1.0f;
  }
  else
  {
    return config_.huber_threshold_ / abs_residual;
  }
}

Point ScanOptimizer::transformPoint(const Point& pt, const Pose& transform) const
{
  Tf tf = transform.toTf();
  return pt * tf;
}

}  // namespace vineslam_core
