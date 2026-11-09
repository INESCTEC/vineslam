/**
 * @file icp.cpp
 * @brief Point-to-point ICP (see icp.h)
 */

#include <vineslam_core/algorithms/mapping/icp.h>

#include <Eigen/Dense>

#include <cmath>
#include <limits>

namespace vineslam_core
{

float icpFitness(const std::vector<Eigen::Vector3f>& source, const KdTree3& target, const Eigen::Isometry3f& transform)
{
  if (source.empty() || target.size() == 0)
  {
    return std::numeric_limits<float>::infinity();
  }
  std::vector<size_t> idx;
  std::vector<float> sq;
  double sum = 0.0;
  for (const auto& p : source)
  {
    target.knn(transform * p, 1, idx, sq);
    sum += sq[0];
  }
  return static_cast<float>(sum / static_cast<double>(source.size()));
}

IcpResult icpPointToPoint(const std::vector<Eigen::Vector3f>& source, const KdTree3& target, const IcpConfig& config, const Eigen::Isometry3f& guess)
{
  IcpResult result;
  result.transform_ = guess;
  if (source.size() < 3 || target.size() < 3)
  {
    result.fitness_ = std::numeric_limits<float>::infinity();
    return result;
  }
  const float max_sq = config.max_correspondence_ * config.max_correspondence_;
  std::vector<size_t> idx;
  std::vector<float> sq;
  double previous_mse = std::numeric_limits<double>::infinity();
  for (int it = 0; it < config.iterations_; ++it)
  {
    Eigen::Matrix3Xf src(3, source.size()), dst(3, source.size());
    size_t n = 0;
    double mse = 0.0;
    for (const auto& p : source)
    {
      const Eigen::Vector3f q = result.transform_ * p;
      target.knn(q, 1, idx, sq);
      if (sq[0] > max_sq)
      {
        continue;
      }
      src.col(static_cast<Eigen::Index>(n)) = q;
      dst.col(static_cast<Eigen::Index>(n)) = target.points()[idx[0]];
      mse += sq[0];
      ++n;
    }
    result.iterations_ = it + 1;
    result.correspondences_ = n;
    if (n < 3)
    {
      break;
    }
    mse /= static_cast<double>(n);
    // Closed-form rigid alignment of the pairs (Umeyama, no scale)
    const Eigen::Matrix4f T = Eigen::umeyama(src.leftCols(static_cast<Eigen::Index>(n)), dst.leftCols(static_cast<Eigen::Index>(n)), false);
    Eigen::Isometry3f delta = Eigen::Isometry3f::Identity();
    delta.linear() = T.topLeftCorner<3, 3>();
    delta.translation() = T.topRightCorner<3, 1>();
    result.transform_ = delta * result.transform_;
    const float angle = Eigen::AngleAxisf(delta.linear()).angle();
    const float change = angle * angle + delta.translation().squaredNorm();
    if (change < config.transformation_epsilon_ || std::abs(previous_mse - mse) < config.fitness_epsilon_)
    {
      result.converged_ = true;
      break;
    }
    previous_mse = mse;
  }
  result.fitness_ = icpFitness(source, target, result.transform_);
  return result;
}

}  // namespace vineslam_core
