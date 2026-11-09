/**
 * @file lidar_measurement_model.cpp
 * @brief CPU implementation of LiDAR measurement model
 */

#include <vineslam_core/algorithms/localization/measurement_models/lidar_measurement_model.h>

#include <cmath>
#include <algorithm>
#include <chrono>
#include <iostream>

namespace vineslam_core
{

// ============================================================================
// Constructor / Destructor
// ============================================================================

LiDARMeasurementModel::LiDARMeasurementModel(const LiDARMeasurementModelConfig& config, TopologicalMap* topological_map) : config_(config), topological_map_(topological_map), has_features_(false), correspondence_builder_(config.correspondences_)
{
}

// ============================================================================
// Public Interface
// ============================================================================

void LiDARMeasurementModel::updateFeatures(const std::vector<Corner>& corners, const std::vector<Planar>& planars, const std::vector<Point>& ground_points)
{
  current_corners_ = corners;
  current_planars_ = planars;
  current_ground_points_ = ground_points;
  has_features_ = (!corners.empty() || !planars.empty() || !ground_points.empty());
  measurement_count_++;
}

void LiDARMeasurementModel::applyMeasurementModel(std::vector<Particle>& particles)
{
  if (!has_features_ || !topological_map_)
  {
    return;
  }
  applyPointToPlane(particles);
}

namespace
{
// Weighted mean of the particle poses (circular mean for the angles) and their spread
Pose meanParticlePose(const std::vector<Particle>& particles, float& spread_xy, float& spread_yaw)
{
  double w_sum = 0.0, x = 0.0, y = 0.0, z = 0.0;
  double cR = 0.0, sR = 0.0, cP = 0.0, sP = 0.0, cY = 0.0, sY = 0.0;
  for (const auto& p : particles)
  {
    const double w = p.weight_;
    w_sum += w;
    x += w * p.pose_.x_;
    y += w * p.pose_.y_;
    z += w * p.pose_.z_;
    cR += w * std::cos(p.pose_.R_);
    sR += w * std::sin(p.pose_.R_);
    cP += w * std::cos(p.pose_.P_);
    sP += w * std::sin(p.pose_.P_);
    cY += w * std::cos(p.pose_.Y_);
    sY += w * std::sin(p.pose_.Y_);
  }
  if (w_sum <= 0.0)
  {
    spread_xy = spread_yaw = 0.0f;
    return particles.front().pose_;
  }
  const Pose mean(x / w_sum, y / w_sum, z / w_sum, std::atan2(sR, cR), std::atan2(sP, cP), std::atan2(sY, cY));
  double var_xy = 0.0, var_yaw = 0.0;
  for (const auto& p : particles)
  {
    const double dx = p.pose_.x_ - mean.x_, dy = p.pose_.y_ - mean.y_;
    const double dyaw = std::remainder(p.pose_.Y_ - mean.Y_, 2.0 * M_PI);
    var_xy += p.weight_ * (dx * dx + dy * dy);
    var_yaw += p.weight_ * dyaw * dyaw;
  }
  spread_xy = static_cast<float>(std::sqrt(var_xy / w_sum));
  spread_yaw = static_cast<float>(std::sqrt(var_yaw / w_sum));
  return mean;
}
}  // namespace

void LiDARMeasurementModel::applyPointToPlane(std::vector<Particle>& particles)
{
  buildCorrespondences(particles);
  const auto t0 = std::chrono::steady_clock::now();

  std::vector<float> log_w(particles.size());
  size_t used = 0;
  for (size_t i = 0; i < particles.size(); ++i)
  {
    log_w[i] = -robustCost(correspondences_, particles[i].transform_, config_.robust_cost_, used);
  }
  diagnostics_.used_ = used;
  if (used == 0)
  {
    // Nothing to compare the particles with: leave their weights unchanged
    diagnostics_.tempering_ = 0.0f;
    diagnostics_.ess_ = 1.0f;
    diagnostics_.weighting_time_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return;
  }

  // Tempering: neighbouring features of the same surface are not independent measurements
  const float tempering = config_.effective_features_ / static_cast<float>(used);
  const float max_log_w = tempering * *std::max_element(log_w.begin(), log_w.end());
  double sum = 0.0, sum_sq = 0.0;
  for (size_t i = 0; i < particles.size(); ++i)
  {
    const double factor = std::exp(tempering * log_w[i] - max_log_w);  // in (0, 1], best particle 1
    particles[i].weight_ *= static_cast<float>(factor);
    sum += factor;
    sum_sq += factor * factor;
  }
  // Outliers at the reference pose: how much of the scan the kernel is protecting against
  const Tf reference = diagnostics_.reference_pose_.toTf();
  const float c = config_.robust_cost_.kernel_scale_;
  const float sigma2 = config_.robust_cost_.sigma_sensor_ * config_.robust_cost_.sigma_sensor_;
  std::vector<float> abs_residuals;
  abs_residuals.reserve(used);
  size_t outliers = 0;
  for (const auto& corr : correspondences_)
  {
    if (corr.kind_ == FeatureKind::CORNER && !config_.robust_cost_.use_corners_)
    {
      continue;
    }
    const float r = std::abs(corr.residual(reference));
    abs_residuals.push_back(r);
    outliers += r * r > c * c * (sigma2 + corr.thickness_ * corr.thickness_) ? 1 : 0;
  }
  std::nth_element(abs_residuals.begin(), abs_residuals.begin() + abs_residuals.size() / 2, abs_residuals.end());
  diagnostics_.median_residual_ = abs_residuals[abs_residuals.size() / 2];
  diagnostics_.outlier_fraction_ = static_cast<float>(outliers) / static_cast<float>(used);

  diagnostics_.tempering_ = tempering;
  diagnostics_.ess_ = static_cast<float>(sum * sum / (sum_sq * static_cast<double>(particles.size())));
  diagnostics_.weighting_time_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void LiDARMeasurementModel::buildCorrespondences(const std::vector<Particle>& particles)
{
  if (particles.empty())
  {
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  diagnostics_.reference_pose_ = meanParticlePose(particles, diagnostics_.spread_xy_, diagnostics_.spread_yaw_);
  static const std::vector<Corner> no_corners;
  static const std::vector<Planar> no_planars;
  static const std::vector<Point> no_ground;
  correspondence_builder_.build(*topological_map_, diagnostics_.reference_pose_.toTf(), config_.use_corners_ ? current_corners_ : no_corners, config_.use_planars_ ? current_planars_ : no_planars,
                                config_.use_ground_plane_ ? current_ground_points_ : no_ground, correspondences_, &diagnostics_.build_);
  const auto t1 = std::chrono::steady_clock::now();
  diagnostics_.build_time_ms_ = std::chrono::duration<float, std::milli>(t1 - t0).count();
  diagnostics_.updates_++;
}

bool LiDARMeasurementModel::hasValidData() const
{
  return has_features_;
}

void LiDARMeasurementModel::reset()
{
  current_corners_.clear();
  current_planars_.clear();
  current_ground_points_.clear();
  has_features_ = false;
}

void LiDARMeasurementModel::updateConfig(const LiDARMeasurementModelConfig& config)
{
  config_ = config;
  correspondence_builder_ = CorrespondenceBuilder(config_.correspondences_);
}

size_t LiDARMeasurementModel::getMeasurementCount() const
{
  return measurement_count_;
}

std::string LiDARMeasurementModel::getName() const
{
  return "LiDARMeasurementModel";
}

}  // namespace vineslam_core
