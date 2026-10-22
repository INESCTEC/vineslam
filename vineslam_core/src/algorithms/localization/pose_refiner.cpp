/**
 * @file pose_refiner.cpp
 * @brief Gauss-Newton point-to-plane refinement (see pose_refiner.h)
 */

#include <vineslam_core/algorithms/localization/pose_refiner.h>

#include <Eigen/Eigenvalues>

#include <chrono>
#include <cmath>

namespace vineslam_core
{

namespace
{

inline float angleDiff(float a, float b)
{
  return std::remainder(a - b, 2.0f * static_cast<float>(M_PI));
}

}  // namespace

PoseRefiner::PoseRefiner(const PoseRefinerConfig& config, const CorrespondenceBuilderConfig& correspondences) : config_(config), builder_(correspondences)
{
  config_.robust_cost_.use_corners_ = false;
}

Pose PoseRefiner::dominantClusterPose(const std::vector<Particle>& particles, float& mass_fraction) const
{
  mass_fraction = 0.0f;
  if (particles.empty())
  {
    return Pose();
  }
  const float r2 = config_.cluster_radius_xy_ * config_.cluster_radius_xy_;
  auto near = [&](const Particle& a, const Particle& b) {
    const float dx = a.pose_.x_ - b.pose_.x_, dy = a.pose_.y_ - b.pose_.y_;
    return dx * dx + dy * dy <= r2 && std::abs(angleDiff(a.pose_.Y_, b.pose_.Y_)) <= config_.cluster_radius_yaw_;
  };

  // Densest particle: largest weight in its neighbourhood (O(n^2), n is a few hundred)
  size_t best = 0;
  double best_mass = -1.0, total = 0.0;
  for (size_t i = 0; i < particles.size(); ++i)
  {
    total += particles[i].weight_;
    double mass = 0.0;
    for (const auto& q : particles)
    {
      mass += near(particles[i], q) ? q.weight_ : 0.0;
    }
    if (mass > best_mass)
    {
      best_mass = mass;
      best = i;
    }
  }

  // Weighted mean of its neighbourhood, angles as offsets from the densest particle
  const Pose& ref = particles[best].pose_;
  double w_sum = 0.0, x = 0.0, y = 0.0, z = 0.0, dR = 0.0, dP = 0.0, dY = 0.0;
  for (const auto& q : particles)
  {
    if (!near(particles[best], q))
    {
      continue;
    }
    const double w = q.weight_;
    w_sum += w;
    x += w * q.pose_.x_;
    y += w * q.pose_.y_;
    z += w * q.pose_.z_;
    dR += w * angleDiff(q.pose_.R_, ref.R_);
    dP += w * angleDiff(q.pose_.P_, ref.P_);
    dY += w * angleDiff(q.pose_.Y_, ref.Y_);
  }
  if (w_sum <= 0.0)
  {
    return ref;
  }
  mass_fraction = total > 0.0 ? static_cast<float>(w_sum / total) : 0.0f;
  return Pose(x / w_sum, y / w_sum, z / w_sum, ref.R_ + dR / w_sum, ref.P_ + dP / w_sum, angleDiff(ref.Y_ + static_cast<float>(dY / w_sum), 0.0f));
}

RefineResult PoseRefiner::refine(TopologicalMap& map, const Pose& initial_pose, const std::vector<Planar>& planars, const std::vector<Point>& ground_points) const
{
  const auto t0 = std::chrono::steady_clock::now();
  RefineResult result;
  result.initial_pose_ = initial_pose;
  result.pose_ = initial_pose;

  static const std::vector<Corner> no_corners;
  const float L = config_.yaw_length_;
  const float c2 = config_.robust_cost_.kernel_scale_ * config_.robust_cost_.kernel_scale_;
  const float sigma_sensor2 = config_.robust_cost_.sigma_sensor_ * config_.robust_cost_.sigma_sensor_;
  // Tempered information below this is a degenerate direction
  const float min_info = 1.0f / (config_.degeneracy_max_std_ * config_.degeneracy_max_std_);

  Pose pose = initial_pose;
  std::vector<GeometricCorrespondence> corrs;
  Eigen::Matrix3f covariance_scaled = Eigen::Matrix3f::Zero();
  auto finish = [&](RefineOutcome outcome) {
    result.outcome_ = outcome;
    result.time_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return result;
  };

  for (int it = 0; it < config_.iterations_; ++it)
  {
    const Tf tf = pose.toTf();
    builder_.build(map, tf, no_corners, planars, ground_points, corrs);
    // Normal equations in scaled variables (x, y, yaw * L)
    Eigen::Matrix3f H = Eigen::Matrix3f::Zero();
    Eigen::Vector3f g = Eigen::Vector3f::Zero();
    size_t used = 0;
    for (const auto& corr : corrs)
    {
      if (corr.type_ != PrimitiveType::PLANE_FIT)
      {
        continue;
      }
      const Point X = corr.feature_ * tf;
      const Eigen::Vector3f v(X.x_ - pose.x_, X.y_ - pose.y_, X.z_ - pose.z_);  // lever arm from the robot, map frame
      const Eigen::Vector3f& n = corr.direction_;
      const float r = n.dot(Eigen::Vector3f(X.x_, X.y_, X.z_) - corr.point_);
      // d(R(yaw) v)/dyaw = z x v
      const Eigen::Vector3f J(n.x(), n.y(), (n.y() * v.x() - n.x() * v.y()) / L);
      const float sigma2 = sigma_sensor2 + corr.thickness_ * corr.thickness_;
      const float w = 1.0f / (sigma2 * (1.0f + r * r / (sigma2 * c2)));  // Cauchy IRLS weight / sigma^2
      H += w * J * J.transpose();
      g += w * r * J;
      ++used;
    }
    result.used_ = used;
    result.iterations_ = it + 1;
    if (used < config_.min_used_)
    {
      return finish(RefineOutcome::FEW_CORRESPONDENCES);
    }

    // Step restricted to the directions the scan constrains
    const float tempering = config_.effective_features_ / static_cast<float>(used);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig(H);
    Eigen::Vector3f step = Eigen::Vector3f::Zero();
    covariance_scaled.setZero();
    result.degenerate_dirs_ = 0;
    for (int i = 0; i < 3; ++i)
    {
      const float lambda = eig.eigenvalues()(i);
      const Eigen::Vector3f vi = eig.eigenvectors().col(i);
      result.std_(i) = lambda > 0.0f ? 1.0f / std::sqrt(tempering * lambda) : INFINITY;
      if (tempering * lambda < min_info)
      {
        ++result.degenerate_dirs_;
        continue;
      }
      step -= (vi.dot(g) / lambda) * vi;
      covariance_scaled += vi * vi.transpose() / (tempering * lambda);
    }
    // Least constrained direction (smallest eigenvalue) relative to the robot heading
    const Eigen::Vector3f weak = eig.eigenvectors().col(0);
    const float weak_xy = std::hypot(weak.x(), weak.y());
    result.weak_dir_heading_ = std::acos(std::min(1.0f, std::abs(weak.x() * std::cos(pose.Y_) + weak.y() * std::sin(pose.Y_)) / std::max(weak_xy, 1e-6f)));
    if (result.degenerate_dirs_ == 3)
    {
      return finish(RefineOutcome::ALL_DEGENERATE);
    }

    pose.x_ += step.x();
    pose.y_ += step.y();
    pose.Y_ = angleDiff(pose.Y_ + step.z() / L, 0.0f);
    if (step.norm() < 1e-4f)
    {
      break;
    }
  }

  // Costs of both poses against the correspondences of the refined one
  builder_.build(map, pose.toTf(), no_corners, planars, ground_points, corrs);
  size_t used = 0;
  result.initial_cost_ = robustCost(corrs, initial_pose.toTf(), config_.robust_cost_, used);
  result.final_cost_ = robustCost(corrs, pose.toTf(), config_.robust_cost_, used);

  result.dx_ = pose.x_ - initial_pose.x_;
  result.dy_ = pose.y_ - initial_pose.y_;
  result.dyaw_ = angleDiff(pose.Y_, initial_pose.Y_);
  const Eigen::Vector3f unscale(1.0f, 1.0f, 1.0f / L);
  result.covariance_ = unscale.asDiagonal() * covariance_scaled * unscale.asDiagonal();

  if (std::hypot(result.dx_, result.dy_) > config_.max_correction_xy_ || std::abs(result.dyaw_) > config_.max_correction_yaw_)
  {
    return finish(RefineOutcome::TOO_LARGE);
  }
  if (!(result.final_cost_ < result.initial_cost_))
  {
    return finish(RefineOutcome::COST_INCREASED);
  }
  result.pose_ = pose;
  return finish(RefineOutcome::ACCEPTED);
}

}  // namespace vineslam_core
