/**
 * @file lidar_measurement_model.h
 * @brief LiDAR-based measurement model for particle filter localization
 *
 * Implements weight calculation using corner and planar features.
 */

#pragma once

#include <vineslam_core/algorithms/localization/measurement_models/correspondence_builder.h>
#include <vineslam_core/algorithms/localization/measurement_models/measurement_model_base.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/maps/topological_map.h>

#include <vector>
#include <memory>

namespace vineslam_core
{

/**
 * @struct LiDARMeasurementModelConfig
 * @brief Configuration parameters for LiDAR measurement model
 */
struct LiDARMeasurementModelConfig
{
  // Point-to-plane likelihood (Fase 1 F1.3): shared plane/line correspondences, robust Cauchy cost, tempered
  RobustCostConfig robust_cost_;      ///< Noise, kernel and corner use
  float effective_features_ = 10.0f;  ///< Tempering: the matched features count as this many independent ones

  // Plane/line correspondences built once per update at the mean predicted pose (Fase 1 F1.2)
  CorrespondenceBuilderConfig correspondences_;  ///< Neighbourhood and primitive fit parameters

  // Computation settings
  bool use_lidar_ = true;               ///< Enable LiDAR usage
  bool use_corners_ = use_lidar_;       ///< Enable corner feature matching
  bool use_planars_ = use_lidar_;       ///< Enable planar feature matching
  bool use_ground_plane_ = use_lidar_;  ///< Enable ground plane feature matching
};

/**
 * @struct LiDARCorrespondenceDiagnostics
 * @brief What the correspondence builder found in the last update (see LiDARMeasurementModelConfig)
 */
struct LiDARCorrespondenceDiagnostics
{
  size_t updates_ = 0;              ///< Updates with correspondences built so far
  CorrespondenceBuildStats build_;  ///< Per feature kind counters
  Pose reference_pose_;             ///< Mean of the predicted particles, where the map was searched
  float spread_xy_ = 0.0f;          ///< Std dev of the predicted particles in x/y (combined) [m]
  float spread_yaw_ = 0.0f;         ///< Std dev of the predicted particles in yaw [rad]
  float build_time_ms_ = 0.0f;
  float weighting_time_ms_ = 0.0f;  ///< Per-particle weighting (v2 or point-to-plane)
  // POINT_TO_PLANE only
  size_t used_ = 0;                ///< Correspondences in the cost (planes, plus lines with use_corners_)
  float tempering_ = 0.0f;         ///< effective_features_ / used_
  float ess_ = 0.0f;               ///< Effective sample size of the LiDAR factor alone, fraction of the particles
  float outlier_fraction_ = 0.0f;  ///< Used correspondences beyond the kernel scale (|r| > c sigma_i) at the reference pose
  float median_residual_ = 0.0f;   ///< Median |r| of the used correspondences at the reference pose [m]
};

/**
 * @class LiDARMeasurementModel
 * @brief Measurement model using LiDAR corner and planar features
 *
 * Calculates particle weights based on how well current LiDAR features
 * match with features stored in the map.
 */
class LiDARMeasurementModel : public MeasurementModelBase
{
public:
  /**
   * @brief Constructor
   * @param config Configuration parameters
   * @param topological_map Pointer to the topological map containing features
   */
  LiDARMeasurementModel(const LiDARMeasurementModelConfig& config, TopologicalMap* topological_map);

  ~LiDARMeasurementModel() override = default;

  /**
   * @brief Update current features for measurement
   * @param corners Current corner features
   * @param planars Current planar features
   * @param ground_points Current ground plane features
   */
  void updateFeatures(const std::vector<Corner>& corners, const std::vector<Planar>& planars, const std::vector<Point>& ground_points);

  /**
   * @brief Apply measurement model to all particles
   * @param particles Vector of particles to update weights
   */
  void applyMeasurementModel(std::vector<Particle>& particles) override;

  /**
   * @brief Check if valid measurement data is available
   * @return True if features are available
   */
  bool hasValidData() const override;

  /**
   * @brief Get number of measurements processed
   *
   * @return Measurement count
   */
  size_t getMeasurementCount() const override;

  /**
   * @brief Get model name
   *
   * @return Model name string
   */
  std::string getName() const override;

  /**
   * @brief Reset measurement model state
   */
  void reset();

  /**
   * @brief Get current configuration
   */
  const LiDARMeasurementModelConfig& getConfig() const
  {
    return config_;
  }

  /**
   * @brief Update configuration
   */
  void updateConfig(const LiDARMeasurementModelConfig& config);

  /**
   * @brief Diagnostics of the last update with correspondence_diagnostics_ enabled
   */
  const LiDARCorrespondenceDiagnostics& getCorrespondenceDiagnostics() const
  {
    return diagnostics_;
  }

  /**
   * @brief Correspondences of the last update with correspondence_diagnostics_ enabled
   */
  const std::vector<GeometricCorrespondence>& getCorrespondences() const
  {
    return correspondences_;
  }

private:
  // ========================================================================
  // Member Variables
  // ========================================================================

  LiDARMeasurementModelConfig config_;  ///< Configuration parameters
  TopologicalMap* topological_map_;     ///< Pointer to map for feature lookup

  // Current features
  std::vector<Corner> current_corners_;       ///< Current corner features
  std::vector<Planar> current_planars_;       ///< Current planar features
  std::vector<Point> current_ground_points_;  ///< Current ground plane features
  bool has_features_;                         ///< Flag indicating if features are available

  size_t measurement_count_ = 0;  ///> Measurement counter

  /**
   * @brief Build the correspondences at the mean of the particles and fill diagnostics_
   */
  void buildCorrespondences(const std::vector<Particle>& particles);

  /**
   * @brief POINT_TO_PLANE weighting: w_p *= exp(-tempering * cost_p), cost from robustCost()
   */
  void applyPointToPlane(std::vector<Particle>& particles);

  CorrespondenceBuilder correspondence_builder_;
  std::vector<GeometricCorrespondence> correspondences_;
  LiDARCorrespondenceDiagnostics diagnostics_;
};

}  // namespace vineslam_core
