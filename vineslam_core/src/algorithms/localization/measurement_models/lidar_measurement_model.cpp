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

LiDARMeasurementModel::LiDARMeasurementModel(const LiDARMeasurementModelConfig& config, TopologicalMap* topological_map)
  : config_(config), topological_map_(topological_map), has_features_(false), correspondence_builder_(config.correspondences_), gpu_initialized_(false)
{
  // Initialize normalizers
  normalizer_corner_ = 1.0f / (config_.sigma_corner_matching_ * std::sqrt(2.0f * M_PI));
  normalizer_planar_ = 1.0f / (config_.sigma_planar_matching_ * std::sqrt(2.0f * M_PI));
  normalizer_ground_plane_ = 1.0f / (config_.sigma_ground_plane_matching_ * std::sqrt(2.0f * M_PI));

  // Initialize GPU if enabled
  if (config_.use_gpu_)
  {
    gpu_initialized_ = initializeGPU();
    if (!gpu_initialized_)
    {
      std::cerr << "[LiDARMeasurementModel] Failed to initialize GPU, falling back to CPU" << std::endl;
      config_.use_gpu_ = false;
    }
  }
}

LiDARMeasurementModel::~LiDARMeasurementModel()
{
  if (gpu_initialized_)
  {
    cleanupGPU();
  }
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

  // Update normalizers for simple weight calculation
  if (config_.use_simple_weights_)
  {
    if (!current_corners_.empty())
    {
      float sigma_corner = static_cast<float>(current_corners_.size()) / config_.simple_weight_factor_;
      normalizer_corner_ = 1.0f / (sigma_corner * std::sqrt(2.0f * M_PI));
    }

    if (!current_planars_.empty())
    {
      float sigma_planar = static_cast<float>(current_planars_.size()) / config_.simple_weight_factor_;
      normalizer_planar_ = 1.0f / (sigma_planar * std::sqrt(2.0f * M_PI));
    }
  }
}

void LiDARMeasurementModel::applyMeasurementModel(std::vector<Particle>& particles)
{
  if (!has_features_ || !topological_map_)
  {
    return;
  }
  if (config_.likelihood_ == LiDARLikelihood::POINT_TO_PLANE)
  {
    applyPointToPlane(particles);
    return;
  }
  // Choose between GPU and CPU implementation
  if (config_.use_gpu_ && gpu_initialized_)
  {
    applyMeasurementModelGPU(particles);
  }
  else
  {
    if (config_.correspondence_diagnostics_)
    {
      buildCorrespondences(particles);
    }
    const auto t0 = std::chrono::steady_clock::now();
    // CPU implementation
    for (auto& particle : particles)
    {
      float corner_weight = 1.0f;
      float planar_weight = 1.0f;
      float ground_plane_weight = 1.0f;
      // Calculate corner-based weight
      if (config_.use_corners_ && !current_corners_.empty())
      {
        if (config_.use_simple_weights_)
        {
          calculateCornerWeightSimple(particle, corner_weight);
        }
        else
        {
          calculateCornerWeightDistance(particle, corner_weight);
        }
      }
      // Calculate planar-based weight
      if (config_.use_planars_ && !current_planars_.empty())
      {
        if (config_.use_simple_weights_)
        {
          calculatePlanarWeightSimple(particle, planar_weight);
        }
        else
        {
          calculatePlanarWeightDistance(particle, planar_weight);
        }
      }
      // Calculate planar-based weight
      if (config_.use_ground_plane_ && !current_ground_points_.empty())
      {
        calculateGroundPointsWeight(particle, ground_plane_weight);
      }
      // Combine weights
      particle.weight_ *= corner_weight * planar_weight * ground_plane_weight;
    }
    diagnostics_.weighting_time_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }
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
  diagnostics_.check_ = correspondence_builder_.checkAssociations(*topological_map_, correspondences_, particles, config_.association_check_samples_);
  const auto t2 = std::chrono::steady_clock::now();
  diagnostics_.build_time_ms_ = std::chrono::duration<float, std::milli>(t1 - t0).count();
  diagnostics_.check_time_ms_ = std::chrono::duration<float, std::milli>(t2 - t1).count();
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
  bool gpu_state_changed = (config.use_gpu_ != config_.use_gpu_);

  config_ = config;
  correspondence_builder_ = CorrespondenceBuilder(config_.correspondences_);

  // Reinitialize normalizers
  normalizer_corner_ = 1.0f / (config_.sigma_corner_matching_ * std::sqrt(2.0f * M_PI));
  normalizer_planar_ = 1.0f / (config_.sigma_planar_matching_ * std::sqrt(2.0f * M_PI));

  // Handle GPU state changes
  if (gpu_state_changed)
  {
    if (config_.use_gpu_ && !gpu_initialized_)
    {
      gpu_initialized_ = initializeGPU();
    }
    else if (!config_.use_gpu_ && gpu_initialized_)
    {
      cleanupGPU();
      gpu_initialized_ = false;
    }
  }
}

namespace
{
// Keeps the nearest squared distance below the current best
inline void updateNearest(const Point& map_point, const Point& query, float& best_dist_sq, bool& found)
{
  const float dx = query.x_ - map_point.x_;
  const float dy = query.y_ - map_point.y_;
  const float dz = query.z_ - map_point.z_;
  const float dist_sq = dx * dx + dy * dy + dz * dz;
  if (dist_sq < best_dist_sq)
  {
    best_dist_sq = dist_sq;
    found = true;
  }
}
}  // namespace

// ============================================================================
// CPU Implementation - Simple Weight Calculation
// ============================================================================

void LiDARMeasurementModel::calculateCornerWeightSimple(const Particle& particle, float& weight)
{
  float w_corners = 0.0f;

  // Transform each corner feature to map frame and check for matches
  for (const auto& corner : current_corners_)
  {
    // Transform feature to map reference frame using particle's transform
    Point X = corner.pos_ * particle.transform_;

    // Binary matching: +1 if any correspondence found
    bool any = false;
    topological_map_->forEachCornerNear(X, config_.search_radius_cells_, [&](const Corner&, const Point&) { return !(any = true); });
    w_corners += any ? 1.0f : 0.0f;
  }

  // Calculate final weight using Gaussian
  float sigma_corner = static_cast<float>(current_corners_.size()) / config_.simple_weight_factor_;
  float normalizer = 1.0f / (sigma_corner * std::sqrt(2.0f * M_PI));

  weight = normalizer * std::exp((1.0f / sigma_corner) * w_corners);
}

void LiDARMeasurementModel::calculatePlanarWeightSimple(const Particle& particle, float& weight)
{
  float w_planars = 0.0f;

  // Transform each planar feature to map frame and check for matches
  for (const auto& planar : current_planars_)
  {
    // Transform feature to map reference frame using particle's transform
    Point X = planar.pos_ * particle.transform_;

    // Binary matching: +1 if any correspondence found
    bool any = false;
    topological_map_->forEachPlanarNear(X, config_.search_radius_cells_, [&](const Planar&, const Point&) { return !(any = true); });
    w_planars += any ? 1.0f : 0.0f;
  }

  // Calculate final weight using Gaussian
  float sigma_planar = static_cast<float>(current_planars_.size()) / config_.simple_weight_factor_;
  float normalizer = 1.0f / (sigma_planar * std::sqrt(2.0f * M_PI));

  weight = normalizer * std::exp((1.0f / sigma_planar) * w_planars);
}

// ============================================================================
// CPU Implementation - Distance-based Weight Calculation
// ============================================================================

void LiDARMeasurementModel::calculateCornerWeightDistance(const Particle& particle, float& weight)
{
  float w_corners = 0.0f;

  for (const auto& corner : current_corners_)
  {
    // Transform feature to map reference frame
    Point X = corner.pos_ * particle.transform_;

    // Find best correspondence (map features and query both in the node frame, no copies)
    float best_dist_sq = config_.max_correspondence_dist_ * config_.max_correspondence_dist_;
    bool found = false;
    topological_map_->forEachCornerNear(X, config_.search_radius_cells_, [&](const Corner& map_corner, const Point& q) {
      updateNearest(map_corner.pos_, q, best_dist_sq, found);
      return true;
    });

    /*
    Corner nearest_corner;
    float best_dist_sq;
    bool found = topological_map_->findNearest(transformed_corner, nearest_corner, best_dist_sq);
    */

    // Add weight contribution if correspondence found
    if (found)
    {
      float exponent = (-1.0f / config_.sigma_corner_matching_) * best_dist_sq;
      w_corners += normalizer_corner_ * std::exp(exponent);
    }
  }

  weight = w_corners;
}

void LiDARMeasurementModel::calculatePlanarWeightDistance(const Particle& particle, float& weight)
{
  float w_planars = 0.0f;

  for (const auto& planar : current_planars_)
  {
    // Transform feature to map reference frame
    Point X = planar.pos_ * particle.transform_;

    // Find best correspondence (map features and query both in the node frame, no copies)
    float best_dist_sq = config_.max_correspondence_dist_ * config_.max_correspondence_dist_;
    bool found = false;
    topological_map_->forEachPlanarNear(X, config_.search_radius_cells_, [&](const Planar& map_planar, const Point& q) {
      updateNearest(map_planar.pos_, q, best_dist_sq, found);
      return true;
    });

    // Add weight contribution if correspondence found
    if (found)
    {
      float exponent = (-1.0f / config_.sigma_planar_matching_) * best_dist_sq;
      w_planars += normalizer_planar_ * std::exp(exponent);
    }
  }

  weight = w_planars;
}

void LiDARMeasurementModel::calculateGroundPointsWeight(const Particle& particle, float& weight)
{
  float w_ground_plane = 0.0f;

  for (const auto& point : current_ground_points_)
  {
    // Transform feature to map reference frame
    Point X = point * particle.transform_;

    // Find best correspondence (map features and query both in the node frame, no copies)
    float best_dist_sq = config_.max_correspondence_dist_ * config_.max_correspondence_dist_;
    bool found = false;
    topological_map_->forEachGroundPointNear(X, config_.search_radius_cells_, [&](const Point& map_ground_point, const Point& q) {
      updateNearest(map_ground_point, q, best_dist_sq, found);
      return true;
    });

    // Add weight contribution if correspondence found
    if (found)
    {
      float exponent = (-1.0f / config_.sigma_ground_plane_matching_) * best_dist_sq;
      w_ground_plane += normalizer_ground_plane_ * std::exp(exponent);
    }
  }

  weight = w_ground_plane;
}
size_t LiDARMeasurementModel::getMeasurementCount() const
{
  return measurement_count_;
}

std::string LiDARMeasurementModel::getName() const
{
  return "LiDARMeasurementModel";
}

// ============================================================================
// GPU Stub Methods (implemented in .cu file)
// ============================================================================

// These are implemented in lidar_measurement_model.cu when CUDA is available
#ifndef USE_CUDA

bool LiDARMeasurementModel::initializeGPU()
{
  std::cerr << "[LiDARMeasurementModel] CUDA not available, GPU initialization failed" << std::endl;
  return false;
}

void LiDARMeasurementModel::cleanupGPU()
{
  // No-op without CUDA
}

void LiDARMeasurementModel::applyMeasurementModelGPU(std::vector<Particle>& particles)
{
  std::cerr << "[LiDARMeasurementModel] CUDA not available, falling back to CPU" << std::endl;
  applyMeasurementModel(particles);
}

void LiDARMeasurementModel::transferParticlesToGPU(const std::vector<Particle>& particles)
{
  // No-op without CUDA
}

void LiDARMeasurementModel::retrieveWeightsFromGPU(std::vector<Particle>& particles)
{
  // No-op without CUDA
}

#endif  // !USE_CUDA

}  // namespace vineslam_core
