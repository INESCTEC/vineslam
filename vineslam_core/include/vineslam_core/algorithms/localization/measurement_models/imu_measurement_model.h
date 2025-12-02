#pragma once

#include <vineslam_core/algorithms/localization/measurement_models/measurement_model_base.h>
#include <vineslam_core/data_structures/geometry/pose.h>

/**
 * @file imu_measurement_model.h
 * @brief IMU measurement model for particle filter localization
 * @author VineSLAM Team
 * @date 2025
 */

namespace vineslam_core
{

/**
 * @brief Configuration for IMU measurement model
 */
struct IMUMeasurementConfig : public MeasurementModelConfig
{
  /** @brief Standard deviation for roll estimate (radians) */
  float sigma_roll_ = 0.05f;

  /** @brief Standard deviation for pitch estimate (radians) */
  float sigma_pitch_ = 0.05f;

  /** @brief Use gyro constraint */
  bool use_gyro_ = true;

  /** @brief Use imu constraint */
  bool use_imu_ = true;

  /** @brief Static offset for pitch compoenent on the IMU observation */
  float offset_pitch_ = 0.0f;
};

/**
 * @brief IMU measurement data (simplified)
 */
struct IMUMeasurement
{
  /** @brief Roll angle [radians] (already processed/filtered) */
  float roll_ = 0.0f;

  /** @brief Pitch angle [radians] (already processed/filtered) */
  float pitch_ = 0.0f;

  /** @brief Measurement timestamp */
  double timestamp_ = 0.0;

  /** @brief Measurement is valid */
  bool valid_ = false;

  /**
   * @brief Default constructor
   */
  IMUMeasurement() = default;

  /**
   * @brief Constructor with processed roll/pitch values
   *
   * @param roll Roll angle [radians]
   * @param pitch Pitch angle [radians]
   * @param timestamp Measurement timestamp
   */
  IMUMeasurement(float roll, float pitch, double timestamp = 0.0);
};

/**
 * @brief IMU measurement model for particle filter
 *
 * This model applies IMU-based attitude constraints to particles using:
 * - Pre-processed roll/pitch values (already filtered/normalized)
 * - Simple Gaussian weighting based on angular differences
 *
 * The model assumes:
 * - Roll/pitch values are already processed and reliable
 * - Input angles are normalized to [-π, π] range
 */
class IMUMeasurementModel : public MeasurementModelBase
{
public:
  /**
   * @brief Constructor with configuration
   *
   * @param config IMU measurement configuration
   */
  explicit IMUMeasurementModel(const IMUMeasurementConfig& config = IMUMeasurementConfig{});

  /**
   * @brief Set IMU measurement data
   *
   * @param measurement IMU measurement data
   */
  void setMeasurement(const IMUMeasurement& measurement);

  /**
   * @brief Apply measurement model to particles
   *
   * @param particles Vector of particles to update
   */
  void applyMeasurementModel(std::vector<Particle>& particles) override;

  /**
   * @brief Get model name
   *
   * @return Model name string
   */
  std::string getName() const override;

  /**
   * @brief Check if model has valid measurement data
   *
   * @return true if valid measurement is available
   */
  bool hasValidData() const override;

  /**
   * @brief Get number of measurements processed
   *
   * @return Measurement count
   */
  size_t getMeasurementCount() const override;

  /**
   * @brief Update configuration
   *
   * @param config New configuration
   */
  void updateConfig(const IMUMeasurementConfig& config);

  /**
   * @brief Get current configuration
   *
   * @return Current configuration
   */
  IMUMeasurementConfig getConfig() const;

  /**
   * @brief Get statistics from last measurement update
   *
   * @param avg_roll_error Output: average roll error across particles
   * @param avg_pitch_error Output: average pitch error across particles
   */
  void getLastMeasurementStats(float& avg_roll_error, float& avg_pitch_error) const;

private:
  /** @brief Configuration */
  IMUMeasurementConfig config_;

  /** @brief Current measurement */
  IMUMeasurement measurement_;

  /** @brief Measurement counter */
  size_t measurement_count_ = 0;

  // Statistics from last update
  mutable float last_avg_roll_error_ = 0.0f;
  mutable float last_avg_pitch_error_ = 0.0f;

  /**
   * @brief Compute roll weight for a particle
   *
   * @param particle Particle to evaluate
   * @return Roll likelihood weight
   */
  float computeRollWeight(const Particle& particle) const;

  /**
   * @brief Compute pitch weight for a particle
   *
   * @param particle Particle to evaluate
   * @return Pitch likelihood weight
   */
  float computePitchWeight(const Particle& particle) const;
};

}  // namespace vineslam_core
