/**
 * @file gnss_measurement_model.h
 * @brief GNSS/GPS measurement model for particle filter localization
 */

#pragma once

#include <vineslam_core/algorithms/localization/measurement_models/measurement_model_base.h>
#include <vineslam_core/data_structures/geometry/pose.h>

namespace vineslam_core
{

/**
 * @brief Configuration for GNSS measurement model
 */
struct GNSSMeasurementConfig : public MeasurementModelConfig
{
  /** @brief Standard deviation for X position (meters) */
  float sigma_x_ = 0.1f;

  /** @brief Standard deviation for Y position (meters) */
  float sigma_y_ = 0.1f;

  /** @brief Standard deviation for Z position (meters) */
  float sigma_z_ = 0.3f;

  /** @brief Standard deviation for heading (radians) */
  float sigma_heading_ = 0.1f;

  /** @brief Use altitude constraint (Z coordinate) */
  bool use_altitude_ = true;

  /** @brief Use heading constraint */
  bool use_gnss_ = true;

  /** @brief Use heading constraint */
  bool use_heading_ = true;

  /** @brief Heading offset due to antennas mounting scheme (degrees) */
  float heading_offset_ = 0.0f;

  /** @brief Datum (origin) of the SLAM system - latitude component (degrees) */
  float datum_latitude_ = 0.0f;

  /** @brief Datum (origin) of the SLAM system - longitude component (degrees) */
  float datum_longitude_ = 0.0f;

  /** @brief Datum (origin) of the SLAM system - altitude component (degrees) */
  float datum_altitude_ = 0.0f;
};

/**
 * @brief GNSS measurement data
 */
struct GNSSMeasurement
{
  /** @brief Position measurement (ENU coordinates) */
  Pose position_;

  /** @brief Position covariance (diagonal elements) */
  Pose position_covariance_;

  /** @brief Heading measurement (radians, optional) */
  float heading_ = 0.0f;

  /** @brief Heading standard deviation (radians) */
  float heading_std_ = 0.05f;

  /** @brief Indicates if heading is valid */
  bool has_heading_ = false;

  /** @brief GPS accuracy/quality indicator */
  float accuracy_ = 1.0f;

  /** @brief Number of satellites */
  int satellites_ = 0;

  /** @brief Measurement is valid */
  bool valid_ = false;

  /**
   * @brief Default constructor
   */
  GNSSMeasurement() = default;

  /**
   * @brief Constructor with position only
   *
   * @param position Position in ENU coordinates
   * @param accuracy GPS accuracy (meters)
   */
  GNSSMeasurement(const Pose& position, float accuracy = 1.0f);

  /**
   * @brief Constructor with position and heading
   *
   * @param position Position in ENU coordinates
   * @param heading Heading in radians
   * @param accuracy GPS accuracy (meters)
   * @param heading_std Heading standard deviation (radians)
   */
  GNSSMeasurement(const Pose& position, float heading, float accuracy = 1.0f, float heading_std = 0.1f);
};

/**
 * @brief GNSS measurement model for particle filter
 *
 * This model applies GPS position and optionally heading constraints to particles.
 * It supports:
 * - 2D position (x, y) with configurable uncertainty
 * - Optional altitude constraint
 * - Optional heading constraint (from GPS compass or dual-antenna)
 * - Adaptive weighting based on GPS accuracy
 */
class GNSSMeasurementModel : public MeasurementModelBase
{
public:
  /**
   * @brief Constructor with configuration
   *
   * @param config GNSS measurement configuration
   */
  explicit GNSSMeasurementModel(const GNSSMeasurementConfig& config = GNSSMeasurementConfig{});

  /**
   * @brief Set GNSS measurement data
   *
   * @param measurement GNSS measurement data
   */
  void setMeasurement(const GNSSMeasurement& measurement);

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
  void updateConfig(const GNSSMeasurementConfig& config);

  /**
   * @brief Get current configuration
   *
   * @return Current configuration
   */
  GNSSMeasurementConfig getConfig() const;

  /**
   * @brief Get statistics from last measurement update
   *
   * @param avg_position_error Output: average position error across particles
   * @param avg_heading_error Output: average heading error across particles
   * @param weight_sum Output: sum of all weights applied
   */
  void getLastMeasurementStats(float& avg_position_error, float& avg_heading_error, float& weight_sum) const;

private:
  /** @brief Configuration */
  GNSSMeasurementConfig config_;

  /** @brief Current measurement */
  GNSSMeasurement measurement_;

  /** @brief Measurement counter */
  size_t measurement_count_ = 0;

  // Statistics from last update
  mutable float last_avg_position_error_ = 0.0f;
  mutable float last_avg_heading_error_ = 0.0f;
  mutable float last_weight_sum_ = 0.0f;

  /**
   * @brief Compute position weight for a particle
   *
   * @param particle Particle to evaluate
   * @return Position likelihood weight
   */
  float computePositionWeight(const Particle& particle) const;

  /**
   * @brief Compute heading weight for a particle
   *
   * @param particle Particle to evaluate
   * @return Heading likelihood weight
   */
  float computeHeadingWeight(const Particle& particle) const;
};

}  // namespace vineslam_core
