/**
 * @file lidar_measurement_model.cpp
 * @brief CPU implementation of LiDAR measurement model
 */

#include <vineslam_core/algorithms/localization/measurement_models/lidar_measurement_model.h>

#include <cmath>
#include <algorithm>
#include <iostream>

namespace vineslam_core
{

// ============================================================================
// Constructor / Destructor
// ============================================================================

LiDARMeasurementModel::LiDARMeasurementModel(const LiDARMeasurementModelConfig& config, TopologicalMap* topological_map) : config_(config), topological_map_(topological_map), has_features_(false), gpu_initialized_(false)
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

  // Choose between GPU and CPU implementation
  if (config_.use_gpu_ && gpu_initialized_)
  {
    applyMeasurementModelGPU(particles);
  }
  else
  {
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
  }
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

    // Get neighbor features from map
    std::vector<Corner> map_corners = topological_map_->getCorners(X.x_, X.y_, X.z_);

    // Binary matching: +1 if any correspondence found
    w_corners += (!map_corners.empty()) ? 1.0f : 0.0f;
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

    // Get neighbor features from map
    std::vector<Planar> map_planars = topological_map_->getPlanars(X.x_, X.y_, X.z_);

    // Binary matching: +1 if any correspondence found
    w_planars += (!map_planars.empty()) ? 1.0f : 0.0f;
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

    // Get neighbor features from map
    std::vector<Corner> map_corners = topological_map_->getCorners(X.x_, X.y_, X.z_);

    // Find best correspondence
    float best_dist_sq = config_.max_correspondence_dist_ * config_.max_correspondence_dist_;
    bool found = false;

    for (const auto& map_corner : map_corners)
    {
      float dx = X.x_ - map_corner.pos_.x_;
      float dy = X.y_ - map_corner.pos_.y_;
      float dz = X.z_ - map_corner.pos_.z_;
      float dist_sq = dx * dx + dy * dy + dz * dz;

      if (dist_sq < best_dist_sq)
      {
        best_dist_sq = dist_sq;
        found = true;
      }
    }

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

    // Get neighbor features from map
    std::vector<Planar> map_planars = topological_map_->getPlanars(X.x_, X.y_, X.z_);

    // Find best correspondence
    float best_dist_sq = config_.max_correspondence_dist_ * config_.max_correspondence_dist_;
    bool found = false;

    for (const auto& map_planar : map_planars)
    {
      float dx = X.x_ - map_planar.pos_.x_;
      float dy = X.y_ - map_planar.pos_.y_;
      float dz = X.z_ - map_planar.pos_.z_;
      float dist_sq = dx * dx + dy * dy + dz * dz;

      if (dist_sq < best_dist_sq)
      {
        best_dist_sq = dist_sq;
        found = true;
      }
    }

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

    // Get neighbor features from map
    std::vector<Point> map_ground_points = topological_map_->getGroundPoints(X.x_, X.y_, X.z_);

    // Find best correspondence
    float best_dist_sq = config_.max_correspondence_dist_ * config_.max_correspondence_dist_;
    bool found = false;

    for (const auto& map_ground_point : map_ground_points)
    {
      float dx = X.x_ - map_ground_point.x_;
      float dy = X.y_ - map_ground_point.y_;
      float dz = X.z_ - map_ground_point.z_;
      float dist_sq = dx * dx + dy * dy + dz * dz;

      if (dist_sq < best_dist_sq)
      {
        best_dist_sq = dist_sq;
        found = true;
      }
    }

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
  return "IMUMeasurementModel";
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
