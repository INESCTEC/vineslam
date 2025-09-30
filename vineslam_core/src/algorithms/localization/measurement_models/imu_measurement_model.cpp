#include <vineslam_core/algorithms/localization/measurement_models/imu_measurement_model.h>

#include <cmath>
#include <algorithm>

namespace vineslam_core
{

// IMUMeasurement Implementation
IMUMeasurement::IMUMeasurement(float roll, float pitch, double timestamp) : roll_(roll), pitch_(pitch), timestamp_(timestamp), valid_(true)
{
}

// IMUMeasurementModel Implementation
IMUMeasurementModel::IMUMeasurementModel(const IMUMeasurementConfig& config) : config_(config)
{
}

void IMUMeasurementModel::setMeasurement(const IMUMeasurement& measurement)
{
  measurement_ = measurement;
  measurement_count_++;
}

void IMUMeasurementModel::applyMeasurementModel(std::vector<Particle>& particles)
{
  if (!hasValidData() || !config_.enabled_)
  {
    return;
  }

  // Reset statistics
  last_avg_roll_error_ = 0.0f;
  last_avg_pitch_error_ = 0.0f;

  size_t valid_particles = 0;

  for (auto& particle : particles)
  {
    if (!particle.isValid())
    {
      continue;
    }

    float total_weight = 1.0f;

    // Apply roll constraint
    float roll_weight = computeRollWeight(particle);
    total_weight *= roll_weight;

    // Apply pitch constraint
    float pitch_weight = computePitchWeight(particle);
    total_weight *= pitch_weight;

    // Clamp weight to configured bounds
    total_weight = std::clamp(total_weight, config_.min_weight_, config_.max_weight_);

    // Update particle weight
    particle.weight_ *= total_weight;
    valid_particles++;
  }

  // Calculate average statistics
  if (valid_particles > 0)
  {
    last_avg_roll_error_ /= static_cast<float>(valid_particles);
    last_avg_pitch_error_ /= static_cast<float>(valid_particles);
  }
}

std::string IMUMeasurementModel::getName() const
{
  return "IMUMeasurementModel";
}

bool IMUMeasurementModel::hasValidData() const
{
  return measurement_.valid_ && isValidValue(measurement_.roll_) && isValidValue(measurement_.pitch_);
}

size_t IMUMeasurementModel::getMeasurementCount() const
{
  return measurement_count_;
}

void IMUMeasurementModel::updateConfig(const IMUMeasurementConfig& config)
{
  config_ = config;
}

IMUMeasurementConfig IMUMeasurementModel::getConfig() const
{
  return config_;
}

void IMUMeasurementModel::getLastMeasurementStats(float& avg_roll_error, float& avg_pitch_error) const
{
  avg_roll_error = last_avg_roll_error_;
  avg_pitch_error = last_avg_pitch_error_;
}

float IMUMeasurementModel::computeRollWeight(const Particle& particle) const
{
  // Calculate roll error
  float roll_error = normalizeAngleDifference(particle.pose_.R_ - measurement_.roll_);
  roll_error = std::abs(roll_error);

  // Update statistics
  last_avg_roll_error_ += roll_error;

  // Compute Gaussian weight
  return computeGaussianWeight(roll_error, config_.sigma_roll_);
}

float IMUMeasurementModel::computePitchWeight(const Particle& particle) const
{
  // Calculate pitch error
  float pitch_error = normalizeAngleDifference(particle.pose_.P_ - measurement_.pitch_);
  pitch_error = std::abs(pitch_error);

  // Update statistics
  last_avg_pitch_error_ += pitch_error;

  // Compute Gaussian weight
  return computeGaussianWeight(pitch_error, config_.sigma_pitch_);
}

}  // namespace vineslam_core
