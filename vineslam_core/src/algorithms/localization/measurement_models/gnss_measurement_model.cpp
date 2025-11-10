#include <vineslam_core/algorithms/localization/measurement_models/gnss_measurement_model.h>

#include <cmath>
#include <algorithm>

namespace vineslam_core
{

// GNSSMeasurement Implementation
GNSSMeasurement::GNSSMeasurement(const Pose& position, float accuracy) : position_(position), accuracy_(accuracy), valid_(true)
{
  // Set covariance based on accuracy
  position_covariance_.x_ = accuracy;
  position_covariance_.y_ = accuracy;
  position_covariance_.z_ = accuracy * 2.0f;  // Z typically less accurate
}

GNSSMeasurement::GNSSMeasurement(const Pose& position, float heading, float accuracy, float heading_std) : position_(position), heading_(heading), accuracy_(accuracy), heading_std_(heading_std), has_heading_(false), valid_(true)
{
  // Set covariance based on accuracy
  position_covariance_.x_ = accuracy;
  position_covariance_.y_ = accuracy;
  position_covariance_.z_ = accuracy * 2.0f;
}

// GNSSMeasurementModel Implementation
GNSSMeasurementModel::GNSSMeasurementModel(const GNSSMeasurementConfig& config) : config_(config)
{
}

void GNSSMeasurementModel::setMeasurement(const GNSSMeasurement& measurement)
{
  measurement_ = measurement;
  measurement_count_++;
}

void GNSSMeasurementModel::applyMeasurementModel(std::vector<Particle>& particles)
{
  if (!hasValidData() || !config_.enabled_)
  {
    return;
  }

  // Reset statistics
  last_avg_position_error_ = 0.0f;
  last_avg_heading_error_ = 0.0f;
  last_weight_sum_ = 0.0f;

  size_t valid_particles = 0;

  for (auto& particle : particles)
  {
    if (!particle.isValid())
    {
      continue;
    }

    float total_weight = 1.0f;

    // Apply position constraint
    float position_weight = computePositionWeight(particle);
    total_weight *= position_weight;

    // Apply heading constraint if available and enabled
    if (config_.use_heading_ && measurement_.has_heading_)
    {
      float heading_weight = computeHeadingWeight(particle);
      total_weight *= heading_weight;
    }

    // Clamp weight to configured bounds
    total_weight = std::clamp(total_weight, config_.min_weight_, config_.max_weight_);

    // Update particle weight
    particle.weight_ *= total_weight;

    last_weight_sum_ += total_weight;
    valid_particles++;
  }

  // Calculate average statistics
  if (valid_particles > 0)
  {
    last_avg_position_error_ /= static_cast<float>(valid_particles);
    last_avg_heading_error_ /= static_cast<float>(valid_particles);
    last_weight_sum_ /= static_cast<float>(valid_particles);
  }
}

std::string GNSSMeasurementModel::getName() const
{
  return "GNSSMeasurementModel";
}

bool GNSSMeasurementModel::hasValidData() const
{
  return measurement_.valid_ && isValidValue(measurement_.position_.x_) && isValidValue(measurement_.position_.y_) && isValidValue(measurement_.accuracy_);
}

size_t GNSSMeasurementModel::getMeasurementCount() const
{
  return measurement_count_;
}

void GNSSMeasurementModel::updateConfig(const GNSSMeasurementConfig& config)
{
  config_ = config;
}

GNSSMeasurementConfig GNSSMeasurementModel::getConfig() const
{
  return config_;
}

void GNSSMeasurementModel::getLastMeasurementStats(float& avg_position_error, float& avg_heading_error, float& weight_sum) const
{
  avg_position_error = last_avg_position_error_;
  avg_heading_error = last_avg_heading_error_;
  weight_sum = last_weight_sum_;
}

float GNSSMeasurementModel::computePositionWeight(const Particle& particle) const
{
  float weight = 1.0f;

  // X position error
  float x_error = std::abs(particle.pose_.x_ - measurement_.position_.x_);
  float x_weight = computeGaussianWeight(x_error, config_.sigma_x_);
  weight *= x_weight;

  // Y position error
  float y_error = std::abs(particle.pose_.y_ - measurement_.position_.y_);
  float y_weight = computeGaussianWeight(y_error, config_.sigma_y_);
  weight *= y_weight;

  // Z position error (if enabled)
  if (config_.use_altitude_)
  {
    float z_error = std::abs(particle.pose_.z_ - measurement_.position_.z_);
    float z_weight = computeGaussianWeight(z_error, config_.sigma_z_);
    weight *= z_weight;
  }

  // Update statistics
  float position_error = std::sqrt(x_error * x_error + y_error * y_error);
  last_avg_position_error_ += position_error;

  return weight;
}

float GNSSMeasurementModel::computeHeadingWeight(const Particle& particle) const
{
  if (!measurement_.has_heading_)
  {
    return 1.0f;
  }

  // Calculate heading error with angle normalization
  float heading_error = normalizeAngleDifference(particle.pose_.Y_ - measurement_.heading_);
  heading_error = std::abs(heading_error);

  // Compute weight
  float weight = computeGaussianWeight(heading_error, config_.sigma_heading_);

  // Update statistics
  last_avg_heading_error_ += heading_error;

  return weight;
}

}  // namespace vineslam_core
