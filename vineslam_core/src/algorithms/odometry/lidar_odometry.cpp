#include <vineslam_core/algorithms/odometry/lidar_odometry.h>

#include <cmath>
#include <iostream>
#include <Eigen/Dense>

namespace vineslam_core
{

// ============================================================================
// LidarOdometry Implementation
// ============================================================================

LidarOdometry::LidarOdometry(const LidarOdometryConfig& config) : config_(config), stats_(), initialized_(false), is_degenerate_(false), matP_(Eigen::MatrixXf::Identity(6, 6))
{
  matcher_ = std::make_unique<FeatureMatcher>(config_.matcher_config_);

  // Initialize transform arrays
  for (int i = 0; i < 6; ++i)
  {
    transform_cur_[i] = 0.0f;
    transform_sum_[i] = 0.0f;
  }
}

bool LidarOdometry::computeOdometry(const std::vector<Corner>& current_corners, const std::vector<Planar>& current_planars, LidarOdometryResult& result)
{
  auto start_time = std::chrono::high_resolution_clock::now();

  result.success_ = false;
  result.is_degenerate_ = false;

  // First frame initialization
  if (!initialized_)
  {
    prev_corners_ = current_corners;
    prev_planars_ = current_planars;

    matcher_->buildKDTrees(prev_corners_, prev_planars_);

    initialized_ = true;
    result.success_ = true;
    result.incremental_pose_ = Pose(0, 0, 0, 0, 0, 0);
    result.accumulated_pose_ = Pose(0, 0, 0, 0, 0, 0);

    return true;
  }

  // Reset transform_cur to zeros (start from identity for this frame)
  for (int i = 0; i < 6; ++i)
  {
    transform_cur_[i] = 0.0f;
  }

  // Build KD-trees from previous frame
  matcher_->buildKDTrees(prev_corners_, prev_planars_);

  // Apply constant velocity model as initial guess if enabled
  if (config_.use_constant_velocity_model_ && transform_accumulator_.isInitialized())
  {
    Pose velocity_estimate = transform_accumulator_.getLastIncrement();
    transform_cur_[0] = velocity_estimate.R_;
    transform_cur_[1] = velocity_estimate.P_;
    transform_cur_[2] = velocity_estimate.Y_;
    transform_cur_[3] = velocity_estimate.x_;
    transform_cur_[4] = velocity_estimate.y_;
    transform_cur_[5] = velocity_estimate.z_;
  }

  // Iterative optimization (LeGO-LOAM style: surface then corner)
  bool converged = false;

  // Phase 1: Optimize using surface features (planar correspondences)
  for (int iter = 0; iter < 25; ++iter)
  {
    // Find correspondences
    Pose current_estimate = arrayToPose(transform_cur_);
    auto planar_corresp = matcher_->findPlanarCorrespondences(current_planars, prev_planars_, current_estimate);

    if (planar_corresp.size() < config_.min_planar_correspondences_)
    {
      break;
    }

    // Solve for transformation update (surface features only update roll, ty, tz)
    if (!calculateTransformationSurf(planar_corresp, iter))
    {
      converged = true;
      break;
    }
  }

  // Phase 2: Optimize using corner features (edge correspondences)
  for (int iter = 0; iter < 25; ++iter)
  {
    // Find correspondences
    Pose current_estimate = arrayToPose(transform_cur_);
    auto corner_corresp = matcher_->findCornerCorrespondences(current_corners, prev_corners_, current_estimate);

    if (corner_corresp.size() < config_.min_corner_correspondences_)
    {
      break;
    }

    // Solve for transformation update (corner features only update pitch, tx, tz)
    if (!calculateTransformationCorner(corner_corresp, iter))
    {
      converged = true;
      break;
    }
  }

  // Calculate timing
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  result.optimization_time_ms_ = duration.count() / 1000.0;

  // Get final correspondences for statistics
  Pose final_estimate = arrayToPose(transform_cur_);
  auto final_corner_corresp = matcher_->findCornerCorrespondences(current_corners, prev_corners_, final_estimate);
  auto final_planar_corresp = matcher_->findPlanarCorrespondences(current_planars, prev_planars_, final_estimate);

  // Check if we have sufficient correspondences
  if (final_corner_corresp.size() < config_.min_corner_correspondences_ && final_planar_corresp.size() < config_.min_planar_correspondences_)
  {
    std::cout << "[LidarOdometry] Insufficient correspondences: corners=" << final_corner_corresp.size() << ", planars=" << final_planar_corresp.size() << std::endl;

    stats_.failed_frames_++;
    stats_.total_frames_processed_++;

    return false;
  }

  // Integrate transformation (accumulate in transform_sum)
  integrateTransformation();

  // Store results
  result.incremental_pose_ = arrayToPose(transform_cur_);
  result.accumulated_pose_ = arrayToPose(transform_sum_);
  result.corner_correspondences_ = final_corner_corresp.size();
  result.planar_correspondences_ = final_planar_corresp.size();
  result.is_degenerate_ = is_degenerate_;
  result.success_ = true;

  // Update for next iteration
  prev_corners_ = current_corners;
  prev_planars_ = current_planars;

  // Store incremental transform for velocity model
  transform_accumulator_.addIncrement(result.incremental_pose_);

  // Update statistics
  updateStats(result);

  return true;
}

bool LidarOdometry::calculateTransformationSurf(const std::vector<PlanarCorrespondence>& correspondences, int iter_count)
{
  int point_sel_num = correspondences.size();
  if (point_sel_num < 10)
    return false;

  Eigen::MatrixXf matA(point_sel_num, 3);
  Eigen::VectorXf matB(point_sel_num);

  // Current transform parameters
  float srx = std::sin(transform_cur_[0]);
  float crx = std::cos(transform_cur_[0]);
  float sry = std::sin(transform_cur_[1]);
  float cry = std::cos(transform_cur_[1]);
  float srz = std::sin(transform_cur_[2]);
  float crz = std::cos(transform_cur_[2]);
  float tx = transform_cur_[3];
  float ty = transform_cur_[4];
  float tz = transform_cur_[5];

  // Precompute coefficients (from LeGO-LOAM)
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

  // Build linear system
  for (size_t i = 0; i < correspondences.size(); ++i)
  {
    const Point& point_ori = correspondences[i].current_point_.pos_;

    // Transform point to previous frame
    Point point_sel = transformToStart(point_ori, transform_cur_);

    // Get plane coefficients from correspondence
    const Point& p1 = correspondences[i].previous_point1_.pos_;
    const Point& p2 = correspondences[i].previous_point2_.pos_;
    const Point& p3 = correspondences[i].previous_point3_.pos_;

    // Calculate plane normal
    float pa = (p2.y_ - p1.y_) * (p3.z_ - p1.z_) - (p3.y_ - p1.y_) * (p2.z_ - p1.z_);
    float pb = (p2.z_ - p1.z_) * (p3.x_ - p1.x_) - (p3.z_ - p1.z_) * (p2.x_ - p1.x_);
    float pc = (p2.x_ - p1.x_) * (p3.y_ - p1.y_) - (p3.x_ - p1.x_) * (p2.y_ - p1.y_);
    float pd = -(pa * p1.x_ + pb * p1.y_ + pc * p1.z_);

    float ps = std::sqrt(pa * pa + pb * pb + pc * pc);
    pa /= ps;
    pb /= ps;
    pc /= ps;
    pd /= ps;

    // Point-to-plane distance
    float pd2 = pa * point_sel.x_ + pb * point_sel.y_ + pc * point_sel.z_ + pd;

    // Weight (Huber-like)
    float s = 1.0f;
    if (iter_count >= 5)
    {
      s = 1.0f - 1.8f * std::abs(pd2) / std::sqrt(std::sqrt(point_sel.x_ * point_sel.x_ + point_sel.y_ * point_sel.y_ + point_sel.z_ * point_sel.z_));
    }

    if (s > 0.1f && pd2 != 0)
    {
      // Compute Jacobian components (only roll, ty, tz for surface)
      float arx = (-a1 * point_ori.x_ + a2 * point_ori.y_ + a3 * point_ori.z_ + a4) * pa + (a5 * point_ori.x_ - a6 * point_ori.y_ + crx * point_ori.z_ + a7) * pb + (a8 * point_ori.x_ - a9 * point_ori.y_ - a10 * point_ori.z_ + a11) * pc;

      float arz = (c1 * point_ori.x_ + c2 * point_ori.y_ + c3) * pa + (c4 * point_ori.x_ - c5 * point_ori.y_ + c6) * pb + (c7 * point_ori.x_ + c8 * point_ori.y_ + c9) * pc;

      float aty = -b6 * pa + c4 * pb + b2 * pc;

      matA(i, 0) = arx;
      matA(i, 1) = arz;
      matA(i, 2) = aty;
      matB(i) = -0.05f * pd2 * s;
    }
    else
    {
      matA(i, 0) = 0;
      matA(i, 1) = 0;
      matA(i, 2) = 0;
      matB(i) = 0;
    }
  }

  // Solve normal equations
  Eigen::Matrix3f matAtA = matA.transpose() * matA;
  Eigen::Vector3f matAtB = matA.transpose() * matB;
  Eigen::Vector3f matX = matAtA.ldlt().solve(matAtB);

  // Degeneracy check (first iteration only)
  if (iter_count == 0)
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigen_solver(matAtA);
    Eigen::Vector3f eigen_values = eigen_solver.eigenvalues();
    Eigen::Matrix3f eigen_vectors = eigen_solver.eigenvectors();

    Eigen::Matrix3f matV2 = eigen_vectors;
    is_degenerate_ = false;

    float eig_thre[3] = { 10, 10, 10 };
    for (int i = 2; i >= 0; i--)
    {
      if (eigen_values(i) < eig_thre[i])
      {
        for (int j = 0; j < 3; j++)
        {
          matV2(i, j) = 0;
        }
        is_degenerate_ = true;
      }
      else
      {
        break;
      }
    }

    // Store degeneracy matrix (expand to 6x6 for compatibility)
    matP_.setIdentity();
    if (is_degenerate_)
    {
      Eigen::Matrix3f matP3 = eigen_vectors * matV2.transpose() * eigen_vectors.inverse();
      matP_.block<3, 3>(0, 0) = matP3;
      matP_.block<3, 3>(0, 3).setZero();
      matP_.block<3, 3>(3, 0).setZero();
      matP_.block<3, 3>(3, 3).setIdentity();
    }
  }

  // Apply degeneracy correction
  if (is_degenerate_)
  {
    Eigen::Vector3f matX2 = matX;
    Eigen::Vector3f matX_corrected = matP_.block<3, 3>(0, 0) * matX2;
    matX = matX_corrected;
  }

  // Update transform
  transform_cur_[0] += matX(0);  // roll
  transform_cur_[2] += matX(1);  // yaw
  transform_cur_[4] += matX(2);  // ty

  // Check for NaN
  for (int i = 0; i < 6; i++)
  {
    if (std::isnan(transform_cur_[i]))
      transform_cur_[i] = 0;
  }

  // Check convergence
  float delta_r = std::sqrt(std::pow(rad2deg(matX(0)), 2) + std::pow(rad2deg(matX(1)), 2));
  float delta_t = std::sqrt(std::pow(matX(2) * 100, 2));

  if (delta_r < 0.1f && delta_t < 0.1f)
  {
    return false;  // Converged
  }

  return true;  // Continue iterating
}

bool LidarOdometry::calculateTransformationCorner(const std::vector<CornerCorrespondence>& correspondences, int iter_count)
{
  int point_sel_num = correspondences.size();
  if (point_sel_num < 10)
    return false;

  Eigen::MatrixXf matA(point_sel_num, 3);
  Eigen::VectorXf matB(point_sel_num);

  // Current transform parameters
  float srx = std::sin(transform_cur_[0]);
  float crx = std::cos(transform_cur_[0]);
  float sry = std::sin(transform_cur_[1]);
  float cry = std::cos(transform_cur_[1]);
  float srz = std::sin(transform_cur_[2]);
  float crz = std::cos(transform_cur_[2]);
  float tx = transform_cur_[3];
  float ty = transform_cur_[4];
  float tz = transform_cur_[5];

  // Precompute coefficients
  float b1 = -crz * sry - cry * srx * srz;
  float b2 = cry * crz * srx - sry * srz;
  float b3 = crx * cry;
  float b4 = tx * -b1 + ty * -b2 + tz * b3;
  float b5 = cry * crz - srx * sry * srz;
  float b6 = cry * srz + crz * srx * sry;
  float b7 = crx * sry;
  float b8 = tz * b7 - ty * b6 - tx * b5;
  float c5 = crx * srz;

  // Build linear system
  for (size_t i = 0; i < correspondences.size(); ++i)
  {
    const Point& point_ori = correspondences[i].current_point_.pos_;

    // Transform point to previous frame
    Point point_sel = transformToStart(point_ori, transform_cur_);

    // Get line points
    const Point& p1 = correspondences[i].previous_point1_.pos_;
    const Point& p2 = correspondences[i].previous_point2_.pos_;

    float x0 = point_sel.x_;
    float y0 = point_sel.y_;
    float z0 = point_sel.z_;
    float x1 = p1.x_;
    float y1 = p1.y_;
    float z1 = p1.z_;
    float x2 = p2.x_;
    float y2 = p2.y_;
    float z2 = p2.z_;

    // Cross product for point-to-line distance
    float m11 = ((x0 - x1) * (y0 - y2) - (x0 - x2) * (y0 - y1));
    float m22 = ((x0 - x1) * (z0 - z2) - (x0 - x2) * (z0 - z1));
    float m33 = ((y0 - y1) * (z0 - z2) - (y0 - y2) * (z0 - z1));

    float a012 = std::sqrt(m11 * m11 + m22 * m22 + m33 * m33);
    float l12 = std::sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) + (z1 - z2) * (z1 - z2));

    float la = ((y1 - y2) * m11 + (z1 - z2) * m22) / a012 / l12;
    float lb = -((x1 - x2) * m11 - (z1 - z2) * m33) / a012 / l12;
    float lc = -((x1 - x2) * m22 + (y1 - y2) * m33) / a012 / l12;
    float ld2 = a012 / l12;

    // Weight
    float s = 1.0f;
    if (iter_count >= 5)
    {
      s = 1.0f - 1.8f * std::abs(ld2);
    }

    if (s > 0.1f && ld2 != 0)
    {
      // Compute Jacobian (only pitch, tx, tz for corners)
      float ary = (b1 * point_ori.x_ + b2 * point_ori.y_ - b3 * point_ori.z_ + b4) * la + (b5 * point_ori.x_ + b6 * point_ori.y_ - b7 * point_ori.z_ + b8) * lc;

      float atx = -b5 * la + c5 * lb + b1 * lc;
      float atz = b7 * la - srx * lb - b3 * lc;

      matA(i, 0) = ary;
      matA(i, 1) = atx;
      matA(i, 2) = atz;
      matB(i) = -0.05f * ld2 * s;
    }
    else
    {
      matA(i, 0) = 0;
      matA(i, 1) = 0;
      matA(i, 2) = 0;
      matB(i) = 0;
    }
  }

  // Solve normal equations
  Eigen::Matrix3f matAtA = matA.transpose() * matA;
  Eigen::Vector3f matAtB = matA.transpose() * matB;
  Eigen::Vector3f matX = matAtA.ldlt().solve(matAtB);

  // Degeneracy check (first iteration only)
  if (iter_count == 0)
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigen_solver(matAtA);
    Eigen::Vector3f eigen_values = eigen_solver.eigenvalues();
    Eigen::Matrix3f eigen_vectors = eigen_solver.eigenvectors();

    Eigen::Matrix3f matV2 = eigen_vectors;
    is_degenerate_ = false;

    float eig_thre[3] = { 10, 10, 10 };
    for (int i = 2; i >= 0; i--)
    {
      if (eigen_values(i) < eig_thre[i])
      {
        for (int j = 0; j < 3; j++)
        {
          matV2(i, j) = 0;
        }
        is_degenerate_ = true;
      }
      else
      {
        break;
      }
    }

    // Store degeneracy matrix
    matP_.setIdentity();
    if (is_degenerate_)
    {
      Eigen::Matrix3f matP3 = eigen_vectors * matV2.transpose() * eigen_vectors.inverse();
      matP_.block<3, 3>(1, 1) = matP3;  // Affect pitch, tx, tz (indices 1,3,5)
    }
  }

  // Apply degeneracy correction
  if (is_degenerate_)
  {
    Eigen::Vector3f matX2 = matX;
    Eigen::Vector3f matX_corrected = matP_.block<3, 3>(1, 1) * matX2;
    matX = matX_corrected;
  }

  // Update transform
  transform_cur_[1] += matX(0);  // pitch
  transform_cur_[3] += matX(1);  // tx
  transform_cur_[5] += matX(2);  // tz

  // Check for NaN
  for (int i = 0; i < 6; i++)
  {
    if (std::isnan(transform_cur_[i]))
      transform_cur_[i] = 0;
  }

  // Check convergence
  float delta_r = std::sqrt(std::pow(rad2deg(matX(0)), 2));
  float delta_t = std::sqrt(std::pow(matX(1) * 100, 2) + std::pow(matX(2) * 100, 2));

  if (delta_r < 0.1f && delta_t < 0.1f)
  {
    return false;  // Converged
  }

  return true;  // Continue iterating
}

void LidarOdometry::integrateTransformation()
{
  // Accumulate rotation using LeGO-LOAM's AccumulateRotation function
  float rx, ry, rz;
  accumulateRotation(transform_sum_[0], transform_sum_[1], transform_sum_[2], -transform_cur_[0], -transform_cur_[1], -transform_cur_[2], rx, ry, rz);

  // Transform translation
  float x1 = std::cos(rz) * transform_cur_[3] - std::sin(rz) * transform_cur_[4];
  float y1 = std::sin(rz) * transform_cur_[3] + std::cos(rz) * transform_cur_[4];
  float z1 = transform_cur_[5];

  float x2 = x1;
  float y2 = std::cos(rx) * y1 - std::sin(rx) * z1;
  float z2 = std::sin(rx) * y1 + std::cos(rx) * z1;

  float tx = transform_sum_[3] - (std::cos(ry) * x2 + std::sin(ry) * z2);
  float ty = transform_sum_[4] - y2;
  float tz = transform_sum_[5] - (-std::sin(ry) * x2 + std::cos(ry) * z2);

  // Update accumulated transform
  transform_sum_[0] = rx;
  transform_sum_[1] = ry;
  transform_sum_[2] = rz;
  transform_sum_[3] = tx;
  transform_sum_[4] = ty;
  transform_sum_[5] = tz;
}

void LidarOdometry::accumulateRotation(float cx, float cy, float cz, float lx, float ly, float lz, float& ox, float& oy, float& oz)
{
  float srx = std::cos(lx) * std::cos(cx) * std::sin(ly) * std::sin(cz) - std::cos(cx) * std::cos(cz) * std::sin(lx) - std::cos(lx) * std::cos(ly) * std::sin(cx);
  ox = -std::asin(srx);

  float srycrx = std::sin(lx) * (std::cos(cy) * std::sin(cz) - std::cos(cz) * std::sin(cx) * std::sin(cy)) + std::cos(lx) * std::sin(ly) * (std::cos(cy) * std::cos(cz) + std::sin(cx) * std::sin(cy) * std::sin(cz)) +
                 std::cos(lx) * std::cos(ly) * std::cos(cx) * std::sin(cy);
  float crycrx = std::cos(lx) * std::cos(ly) * std::cos(cx) * std::cos(cy) - std::cos(lx) * std::sin(ly) * (std::cos(cz) * std::sin(cy) - std::cos(cy) * std::sin(cx) * std::sin(cz)) -
                 std::sin(lx) * (std::sin(cy) * std::sin(cz) + std::cos(cy) * std::cos(cz) * std::sin(cx));
  oy = std::atan2(srycrx / std::cos(ox), crycrx / std::cos(ox));

  float srzcrx = std::sin(cx) * (std::cos(lz) * std::sin(ly) - std::cos(ly) * std::sin(lx) * std::sin(lz)) + std::cos(cx) * std::sin(cz) * (std::cos(ly) * std::cos(lz) + std::sin(lx) * std::sin(ly) * std::sin(lz)) +
                 std::cos(lx) * std::cos(cx) * std::cos(cz) * std::sin(lz);
  float crzcrx = std::cos(lx) * std::cos(lz) * std::cos(cx) * std::cos(cz) - std::cos(cx) * std::sin(cz) * (std::cos(ly) * std::sin(lz) - std::cos(lz) * std::sin(lx) * std::sin(ly)) -
                 std::sin(cx) * (std::sin(ly) * std::sin(lz) + std::cos(ly) * std::cos(lz) * std::sin(lx));
  oz = std::atan2(srzcrx / std::cos(ox), crzcrx / std::cos(ox));
}

Point LidarOdometry::transformToStart(const Point& point, const float transform[6]) const
{
  // Transform point from current frame to start of scan frame
  // Assumes point.intensity encodes scan time (not used here for simplicity)

  float rx = transform[0];
  float ry = transform[1];
  float rz = transform[2];
  float tx = transform[3];
  float ty = transform[4];
  float tz = transform[5];

  float x1 = std::cos(rz) * (point.x_ - tx) + std::sin(rz) * (point.y_ - ty);
  float y1 = -std::sin(rz) * (point.x_ - tx) + std::cos(rz) * (point.y_ - ty);
  float z1 = (point.z_ - tz);

  float x2 = x1;
  float y2 = std::cos(rx) * y1 + std::sin(rx) * z1;
  float z2 = -std::sin(rx) * y1 + std::cos(rx) * z1;

  Point result;
  result.x_ = std::cos(ry) * x2 - std::sin(ry) * z2;
  result.y_ = y2;
  result.z_ = std::sin(ry) * x2 + std::cos(ry) * z2;
  result.intensity_ = point.intensity_;

  return result;
}

Pose LidarOdometry::arrayToPose(const float transform[6]) const
{
  return Pose(transform[3], transform[4], transform[5], transform[0], transform[1], transform[2]);
}

float LidarOdometry::rad2deg(float radians) const
{
  return radians * 180.0f / M_PI;
}

void LidarOdometry::updateStats(const LidarOdometryResult& result)
{
  stats_.total_frames_processed_++;

  if (result.success_)
  {
    stats_.successful_frames_++;

    // Update averages
    double alpha = (stats_.successful_frames_ > 100) ? 0.01 : (1.0 / stats_.successful_frames_);

    stats_.avg_corner_correspondences_ = (1.0 - alpha) * stats_.avg_corner_correspondences_ + alpha * result.corner_correspondences_;
    stats_.avg_planar_correspondences_ = (1.0 - alpha) * stats_.avg_planar_correspondences_ + alpha * result.planar_correspondences_;
    stats_.avg_optimization_time_ms_ = (1.0 - alpha) * stats_.avg_optimization_time_ms_ + alpha * result.optimization_time_ms_;
    stats_.avg_total_time_ms_ = stats_.avg_optimization_time_ms_;  // Simplified

    if (result.is_degenerate_)
    {
      stats_.degenerate_frames_++;
    }
  }
  else
  {
    stats_.failed_frames_++;
  }
}

void LidarOdometry::updateConfig(const LidarOdometryConfig& config)
{
  config_ = config;

  if (matcher_)
  {
    matcher_->updateConfig(config_.matcher_config_);
  }
}

LidarOdometryConfig LidarOdometry::getConfig() const
{
  return config_;
}

LidarOdometryStats LidarOdometry::getStats() const
{
  return stats_;
}

void LidarOdometry::reset()
{
  initialized_ = false;
  is_degenerate_ = false;

  prev_corners_.clear();
  prev_planars_.clear();

  transform_accumulator_.reset();

  for (int i = 0; i < 6; ++i)
  {
    transform_cur_[i] = 0.0f;
    transform_sum_[i] = 0.0f;
  }

  matP_ = Eigen::MatrixXf::Identity(6, 6);
  stats_ = LidarOdometryStats();
}

}  // namespace vineslam_core
