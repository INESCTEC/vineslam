/**
 * @file measurement_model_base.h
 * @brief Base class for all measurement models in particle filter
 */

#pragma once

#include <vineslam_core/algorithms/localization/particle.h>

#include <vector>
#include <string>

namespace vineslam_core
{

/**
 * @brief Abstract base class for measurement models
 *
 * Each measurement model represents a sensor that can update particle weights
 * based on the likelihood of observing the sensor data given each particle's pose.
 */
class MeasurementModelBase
{
public:
  /**
   * @brief Virtual destructor
   */
  virtual ~MeasurementModelBase() = default;

  /**
   * @brief Apply measurement model to update particle weights
   *
   * This method should compute the likelihood of the sensor measurement
   * for each particle and multiply the particle's weight accordingly.
   *
   * @param particles Vector of particles to update (weights modified in-place)
   */
  virtual void applyMeasurementModel(std::vector<Particle>& particles) = 0;

  /**
   * @brief Get human-readable name of the measurement model
   *
   * @return Model name (for debugging/logging)
   */
  virtual std::string getName() const = 0;

  /**
   * @brief Check if measurement model has valid data
   *
   * @return true if the model has valid measurement data ready to apply
   */
  virtual bool hasValidData() const = 0;

  /**
   * @brief Get number of measurements processed by this model
   *
   * @return Count of measurements (for statistics)
   */
  virtual size_t getMeasurementCount() const = 0;

protected:
  /**
   * @brief Helper function to compute Gaussian weight
   *
   * @param error The error/residual value
   * @param sigma Standard deviation
   * @return Gaussian weight = exp(-0.5 * (error/sigma)^2)
   */
  static float computeGaussianWeight(float error, float sigma);

  /**
   * @brief Helper function to normalize angle difference to [-π, π]
   *
   * @param angle_diff Angle difference in radians
   * @return Normalized angle difference
   */
  static float normalizeAngleDifference(float angle_diff);

  /**
   * @brief Helper function to check if value is valid (finite and not NaN)
   *
   * @param value Value to check
   * @return true if value is valid
   */
  static bool isValidValue(float value);
};

/**
 * @brief Configuration base for all measurement models
 */
struct MeasurementModelConfig
{
  /** @brief Enable/disable this measurement model */
  bool enabled_ = true;

  /** @brief Minimum weight threshold (weights below this are set to this value) */
  float min_weight_ = 1e-6f;

  /** @brief Maximum weight threshold (weights above this are clamped) */
  float max_weight_ = 1e6f;
};

}  // namespace vineslam_core
