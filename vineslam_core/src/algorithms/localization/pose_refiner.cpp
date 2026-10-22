/**
 * @file pose_refiner.cpp
 * @brief Gauss-Newton point-to-plane refinement (see pose_refiner.h)
 */

#include <vineslam_core/algorithms/localization/pose_refiner.h>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>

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
  const float L = config_.angle_length_;
  const float c2 = config_.robust_cost_.kernel_scale_ * config_.robust_cost_.kernel_scale_;
  const float sigma_sensor2 = config_.robust_cost_.sigma_sensor_ * config_.robust_cost_.sigma_sensor_;
  // Tempered information below this is a degenerate direction
  const float min_info = 1.0f / (config_.degeneracy_max_std_ * config_.degeneracy_max_std_);

  // Optimised DoFs; angles scaled by L so that all variables are in metres
  std::vector<int> dofs;
  for (int d = 0; d < 6; ++d)
  {
    if (config_.dofs_[d])
    {
      dofs.push_back(d);
    }
  }
  const int k = static_cast<int>(dofs.size());
  auto scale = [L](int d) { return d >= DOF_ROLL ? L : 1.0f; };
  auto usable = [this](const GeometricCorrespondence& corr) { return corr.type_ == PrimitiveType::PLANE_FIT && std::abs(corr.direction_.z()) >= config_.min_normal_z_; };
  auto robust = [&](const std::vector<GeometricCorrespondence>& corrs, const Tf& tf) {
    float cost = 0.0f;
    for (const auto& corr : corrs)
    {
      if (usable(corr))
      {
        const float r = corr.residual(tf);
        cost += 0.5f * c2 * std::log1p(r * r / ((sigma_sensor2 + corr.thickness_ * corr.thickness_) * c2));
      }
    }
    return cost;
  };

  Pose pose = initial_pose;
  std::vector<GeometricCorrespondence> corrs;
  Eigen::Matrix<float, 6, 6> covariance_scaled = Eigen::Matrix<float, 6, 6>::Zero();
  auto finish = [&](RefineOutcome outcome) {
    result.outcome_ = outcome;
    result.time_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return result;
  };
  if (k == 0)
  {
    return finish(RefineOutcome::ALL_DEGENERATE);
  }

  for (int it = 0; it < config_.iterations_; ++it)
  {
    const Tf tf = pose.toTf();
    builder_.build(map, tf, no_corners, planars, ground_points, corrs);
    // Rotation R = Rz(yaw) Ry(pitch) Rx(roll) and its factors, for the angle derivatives
    const Eigen::Matrix3f Rx = Eigen::AngleAxisf(pose.R_, Eigen::Vector3f::UnitX()).toRotationMatrix();
    const Eigen::Matrix3f Ry = Eigen::AngleAxisf(pose.P_, Eigen::Vector3f::UnitY()).toRotationMatrix();
    const Eigen::Matrix3f Rz = Eigen::AngleAxisf(pose.Y_, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    Eigen::MatrixXf H = Eigen::MatrixXf::Zero(k, k);
    Eigen::VectorXf g = Eigen::VectorXf::Zero(k);
    Eigen::VectorXf J(k);
    size_t used = 0;
    for (const auto& corr : corrs)
    {
      if (!usable(corr))
      {
        continue;
      }
      const Point X = corr.feature_ * tf;
      const Eigen::Vector3f Xm(X.x_, X.y_, X.z_);
      const Eigen::Vector3f p(corr.feature_.x_, corr.feature_.y_, corr.feature_.z_);
      const Eigen::Vector3f& n = corr.direction_;
      const float r = n.dot(Xm - corr.point_);
      for (int a = 0; a < k; ++a)
      {
        Eigen::Vector3f dX;
        switch (dofs[a])
        {
          case DOF_X:
            dX = Eigen::Vector3f::UnitX();
            break;
          case DOF_Y:
            dX = Eigen::Vector3f::UnitY();
            break;
          case DOF_Z:
            dX = Eigen::Vector3f::UnitZ();
            break;
          case DOF_ROLL:
            dX = Rz * Ry * Eigen::Vector3f::UnitX().cross(Rx * p);
            break;
          case DOF_PITCH:
            dX = Rz * Eigen::Vector3f::UnitY().cross(Ry * Rx * p);
            break;
          default:  // yaw: lever arm from the robot, map frame
            dX = Eigen::Vector3f::UnitZ().cross(Xm - Eigen::Vector3f(pose.x_, pose.y_, pose.z_));
            break;
        }
        J(a) = n.dot(dX) / scale(dofs[a]);
      }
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
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXf> eig(H);
    Eigen::VectorXf step = Eigen::VectorXf::Zero(k);
    Eigen::MatrixXf cov = Eigen::MatrixXf::Zero(k, k);
    result.std_.setZero();
    result.degenerate_dirs_ = 0;
    for (int i = 0; i < k; ++i)
    {
      const float lambda = eig.eigenvalues()(i);
      const Eigen::VectorXf vi = eig.eigenvectors().col(i);
      result.std_(i) = lambda > 0.0f ? 1.0f / std::sqrt(tempering * lambda) : INFINITY;
      if (tempering * lambda < min_info)
      {
        ++result.degenerate_dirs_;
        continue;
      }
      step -= (vi.dot(g) / lambda) * vi;
      cov += vi * vi.transpose() / (tempering * lambda);
    }
    covariance_scaled.setZero();
    for (int a = 0; a < k; ++a)
    {
      for (int b = 0; b < k; ++b)
      {
        covariance_scaled(dofs[a], dofs[b]) = cov(a, b);
      }
    }
    // Least constrained direction (smallest eigenvalue) relative to the robot heading
    if (config_.dofs_[DOF_X] && config_.dofs_[DOF_Y])
    {
      const Eigen::VectorXf weak = eig.eigenvectors().col(0);
      const auto at = [&](int d) { return weak(static_cast<int>(std::find(dofs.begin(), dofs.end(), d) - dofs.begin())); };
      const float wx = at(DOF_X), wy = at(DOF_Y);
      result.weak_dir_heading_ = std::acos(std::min(1.0f, std::abs(wx * std::cos(pose.Y_) + wy * std::sin(pose.Y_)) / std::max(std::hypot(wx, wy), 1e-6f)));
    }
    if (result.degenerate_dirs_ == k)
    {
      return finish(RefineOutcome::ALL_DEGENERATE);
    }

    float* const values[6] = { &pose.x_, &pose.y_, &pose.z_, &pose.R_, &pose.P_, &pose.Y_ };
    for (int a = 0; a < k; ++a)
    {
      *values[dofs[a]] += step(a) / scale(dofs[a]);
    }
    pose.R_ = angleDiff(pose.R_, 0.0f);
    pose.P_ = angleDiff(pose.P_, 0.0f);
    pose.Y_ = angleDiff(pose.Y_, 0.0f);
    if (step.norm() < 1e-4f)
    {
      break;
    }
  }

  // Costs of both poses against the correspondences of the refined one
  builder_.build(map, pose.toTf(), no_corners, planars, ground_points, corrs);
  result.initial_cost_ = robust(corrs, initial_pose.toTf());
  result.final_cost_ = robust(corrs, pose.toTf());

  result.dx_ = pose.x_ - initial_pose.x_;
  result.dy_ = pose.y_ - initial_pose.y_;
  result.dz_ = pose.z_ - initial_pose.z_;
  result.droll_ = angleDiff(pose.R_, initial_pose.R_);
  result.dpitch_ = angleDiff(pose.P_, initial_pose.P_);
  result.dyaw_ = angleDiff(pose.Y_, initial_pose.Y_);
  Eigen::Matrix<float, 6, 1> unscale;
  for (int d = 0; d < 6; ++d)
  {
    unscale(d) = 1.0f / scale(d);
  }
  result.covariance_ = unscale.asDiagonal() * covariance_scaled * unscale.asDiagonal();

  if (std::hypot(result.dx_, result.dy_) > config_.max_correction_xy_ || std::abs(result.dyaw_) > config_.max_correction_yaw_ || std::abs(result.dz_) > config_.max_correction_z_ ||
      std::max(std::abs(result.droll_), std::abs(result.dpitch_)) > config_.max_correction_tilt_)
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
