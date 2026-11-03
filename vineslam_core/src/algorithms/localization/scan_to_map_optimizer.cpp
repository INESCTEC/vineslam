/**
 * @file scan_to_map_optimizer.cpp
 * @brief Scan-to-map optimisation (see scan_to_map_optimizer.h)
 *
 * Ported from LeGO-LOAM mapOptimization.cpp (cornerOptimization, surfOptimization,
 * LMOptimization, scan2MapOptimization), Copyright (c) 2018, Tixiao Shan, BSD-3-Clause.
 */

#include <vineslam_core/algorithms/localization/scan_to_map_optimizer.h>

#include <Eigen/Dense>

#include <chrono>
#include <cmath>

namespace vineslam_core
{

namespace
{

Eigen::Matrix3f expSO3(const Eigen::Vector3f& w)
{
  const float angle = w.norm();
  if (angle < 1e-9f)
  {
    return Eigen::Matrix3f::Identity();
  }
  return Eigen::AngleAxisf(angle, w / angle).toRotationMatrix();
}

}  // namespace

ScanToMapOptimizer::ScanToMapOptimizer(const ScanToMapConfig& config) : config_(config)
{
}

void ScanToMapOptimizer::cornerRows(const std::vector<Eigen::Vector3f>& corners, const Eigen::Isometry3f& pose, const KdTree3& map, std::vector<Row>& rows) const
{
  std::vector<size_t> idx;
  std::vector<float> sq;
  const auto& m = map.points();
  for (const auto& p : corners)
  {
    const Eigen::Vector3f x0 = pose * p;
    if (map.knn(x0, config_.neighbours_, idx, sq) < config_.neighbours_ || sq.back() >= config_.max_neighbour_sq_dist_)
    {
      continue;
    }
    Eigen::Vector3f c = Eigen::Vector3f::Zero();
    for (size_t i : idx)
    {
      c += m[i];
    }
    c /= static_cast<float>(idx.size());
    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (size_t i : idx)
    {
      const Eigen::Vector3f a = m[i] - c;
      cov += a * a.transpose();
    }
    cov /= static_cast<float>(idx.size());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig(cov);
    const Eigen::Vector3f d = eig.eigenvalues();  // ascending
    if (!(d(2) > config_.line_eigen_ratio_ * d(1)))
    {
      continue;
    }
    const Eigen::Matrix3f& V = eig.eigenvectors();
    // First row of the eigenvector matrix, as the reference implementation (see the header)
    const Eigen::Vector3f dir(V(0, 0), V(0, 1), V(0, 2));
    const Eigen::Vector3f x1 = c + 0.1f * dir, x2 = c - 0.1f * dir;
    const Eigen::Vector3f v = (x0 - x1).cross(x0 - x2);
    const float a012 = v.norm(), l12 = (x1 - x2).norm();
    if (a012 <= 0.0f || l12 <= 0.0f)
    {
      continue;
    }
    const Eigen::Vector3f grad = (x1 - x2).cross(v) / (a012 * l12);  // unit, from the line to the point
    const float ld2 = a012 / l12;
    const float s = 1.0f - 0.9f * std::abs(ld2);
    if (s > config_.min_weight_)
    {
      rows.push_back({ p, s * grad, s * ld2, std::abs(ld2) });
    }
  }
}

void ScanToMapOptimizer::surfaceRows(const std::vector<Eigen::Vector3f>& surfaces, const Eigen::Isometry3f& pose, const KdTree3& map, std::vector<Row>& rows) const
{
  std::vector<size_t> idx;
  std::vector<float> sq;
  const auto& m = map.points();
  Eigen::Matrix<float, Eigen::Dynamic, 3> A(config_.neighbours_, 3);
  const Eigen::VectorXf b = -Eigen::VectorXf::Ones(static_cast<Eigen::Index>(config_.neighbours_));
  for (const auto& p : surfaces)
  {
    const Eigen::Vector3f x0 = pose * p;
    if (map.knn(x0, config_.neighbours_, idx, sq) < config_.neighbours_ || sq.back() >= config_.max_neighbour_sq_dist_)
    {
      continue;
    }
    // Plane n.x + d = 0 through the neighbours: least squares of n.x = -1, then normalised
    for (size_t j = 0; j < idx.size(); ++j)
    {
      A.row(static_cast<Eigen::Index>(j)) = m[idx[j]].transpose();
    }
    Eigen::Vector3f n = A.colPivHouseholderQr().solve(b);
    const float ps = n.norm();
    if (!(ps > 0.0f) || !std::isfinite(ps))
    {
      continue;
    }
    n /= ps;
    const float pd = 1.0f / ps;
    bool valid = true;
    for (size_t i : idx)
    {
      if (std::abs(n.dot(m[i]) + pd) > config_.plane_max_dist_)
      {
        valid = false;
        break;
      }
    }
    if (!valid)
    {
      continue;
    }
    const float pd2 = n.dot(x0) + pd;
    const float s = 1.0f - 0.9f * std::abs(pd2) / std::sqrt(x0.norm());
    if (s > config_.min_weight_)
    {
      rows.push_back({ p, s * n, s * pd2, std::abs(pd2) });
    }
  }
}

ScanToMapResult ScanToMapOptimizer::optimize(const std::vector<Eigen::Vector3f>& corners, const std::vector<Eigen::Vector3f>& surfaces, const Eigen::Isometry3f& guess, const KdTree3& corner_map, const KdTree3& surface_map) const
{
  const auto t0 = std::chrono::steady_clock::now();
  ScanToMapResult result;
  result.pose_ = guess;
  result.scan_corners_ = corners.size();
  result.scan_surfaces_ = surfaces.size();
  if (corner_map.size() < config_.min_map_corners_ || surface_map.size() < config_.min_map_surfaces_)
  {
    return result;
  }
  result.optimised_ = true;
  Eigen::Matrix3f R = guess.linear();
  Eigen::Vector3f t = guess.translation();
  Eigen::Matrix<float, 6, 6> P = Eigen::Matrix<float, 6, 6>::Identity();  // degeneracy projection
  std::vector<Row> rows;
  for (int it = 0; it < config_.iterations_; ++it)
  {
    Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    pose.linear() = R;
    pose.translation() = t;
    rows.clear();
    cornerRows(corners, pose, corner_map, rows);
    const size_t n_corners = rows.size();
    surfaceRows(surfaces, pose, surface_map, rows);
    result.corner_correspondences_ = n_corners;
    result.surface_correspondences_ = rows.size() - n_corners;
    result.iterations_ = it + 1;
    float corner_sum = 0.0f, surface_sum = 0.0f;
    for (size_t i = 0; i < rows.size(); ++i)
    {
      (i < n_corners ? corner_sum : surface_sum) += rows[i].distance_;
    }
    result.corner_residual_ = n_corners > 0 ? corner_sum / static_cast<float>(n_corners) : 0.0f;
    result.surface_residual_ = rows.size() > n_corners ? surface_sum / static_cast<float>(rows.size() - n_corners) : 0.0f;
    if (rows.size() < config_.min_correspondences_)
    {
      continue;  // no update at this iteration
    }
    // Rows: d r / d(w, v) for R <- exp(w) R, t <- t + v: [ (R p) x g, g ]
    Eigen::Matrix<float, 6, 6> AtA = Eigen::Matrix<float, 6, 6>::Zero();
    Eigen::Matrix<float, 6, 1> Atb = Eigen::Matrix<float, 6, 1>::Zero();
    for (const Row& r : rows)
    {
      Eigen::Matrix<float, 6, 1> a;
      a.head<3>() = (R * r.point_).cross(r.coeff_);
      a.tail<3>() = r.coeff_;
      AtA += a * a.transpose();
      Atb -= a * r.residual_;
    }
    float sq = 0.0f;
    for (const Row& r : rows)
    {
      sq += r.residual_ * r.residual_;
    }
    result.information_ = AtA;
    result.residual_variance_ = sq / static_cast<float>(rows.size() - 6);
    Eigen::Matrix<float, 6, 1> x = AtA.colPivHouseholderQr().solve(Atb);
    if (it == 0)
    {
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<float, 6, 6>> eig(AtA);
      const Eigen::Matrix<float, 6, 1> E = eig.eigenvalues();   // ascending
      const Eigen::Matrix<float, 6, 6> V = eig.eigenvectors();  // columns
      result.eigenvalues_ = E;
      result.degenerate_ = false;
      // Rows of V zeroed from the largest eigenvalue down, P = V^-1 V2 (reference implementation, see the header)
      Eigen::Matrix<float, 6, 6> V2 = V;
      for (int i = 5; i >= 0; --i)
      {
        if (E(i) < config_.degeneracy_eigen_threshold_)
        {
          V2.row(i).setZero();
          result.degenerate_ = true;
        }
        else
        {
          break;
        }
      }
      P = V.inverse() * V2;
    }
    if (result.degenerate_)
    {
      x = P * x;
    }
    R = expSO3(x.head<3>()) * R;
    t += x.tail<3>();
    const float delta_r = x.head<3>().norm() * 180.0f / static_cast<float>(M_PI);
    const float delta_t = x.tail<3>().norm() * 100.0f;
    if (delta_r < config_.converged_rotation_deg_ && delta_t < config_.converged_translation_cm_)
    {
      result.converged_ = true;
      break;
    }
  }
  result.pose_.linear() = R;
  result.pose_.translation() = t;
  result.time_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return result;
}

}  // namespace vineslam_core
