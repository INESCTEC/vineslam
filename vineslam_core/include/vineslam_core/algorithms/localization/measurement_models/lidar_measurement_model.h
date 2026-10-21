/**
 * @file lidar_measurement_model.h
 * @brief LiDAR-based measurement model for particle filter localization
 *
 * Implements weight calculation using corner and planar features with both
 * CPU and GPU (CUDA) implementations for performance optimization.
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
 * @brief How the LiDAR features weight the particles
 */
enum class LiDARLikelihood
{
  V2,              ///< Per-particle nearest map point, sum of Gaussians (v2 behaviour)
  POINT_TO_PLANE,  ///< Shared plane/line correspondences (F1.2), robust Cauchy cost, tempered (Fase 1, F1.3)
};

/**
 * @struct LiDARMeasurementModelConfig
 * @brief Configuration parameters for LiDAR measurement model
 */
struct LiDARMeasurementModelConfig
{
  // Feature matching parameters
  float sigma_corner_matching_ = 0.1f;        ///< Standard deviation for corner matching
  float sigma_planar_matching_ = 0.1f;        ///< Standard deviation for planar matching
  float sigma_ground_plane_matching_ = 0.1f;  ///< Standard deviation for ground points matching
  float simple_weight_factor_ = 20.0f;        ///< Factor for simple weight calculation
  float max_correspondence_dist_ = 0.5f;      ///< Maximum distance for feature correspondence
  int search_radius_cells_ = 0;               ///< Map cells searched around each feature: 0 = its own cell only (v2), 1 = 3x3x3 neighbourhood

  // Likelihood selection
  LiDARLikelihood likelihood_ = LiDARLikelihood::V2;  ///< V2 keeps the parameters above; POINT_TO_PLANE uses the ones below
  RobustCostConfig robust_cost_;                      ///< POINT_TO_PLANE: noise, kernel and corner use
  float effective_features_ = 50.0f;                  ///< POINT_TO_PLANE: tempering, the matched features count as this many independent ones

  // Plane/line correspondences built once per update at the mean predicted pose (Fase 1, F1.2).
  // Always built with POINT_TO_PLANE; with V2 only when correspondence_diagnostics_ is set
  // (diagnostics only: the weights are still the v2 ones).
  bool correspondence_diagnostics_ = false;      ///< Build the correspondences and fill getCorrespondenceDiagnostics()
  CorrespondenceBuilderConfig correspondences_;  ///< Neighbourhood and primitive fit parameters
  size_t association_check_samples_ = 0;         ///< Correspondences re-matched with every particle's pose (0 = off)

  // Computation settings
  bool use_lidar_ = true;               ///< Enable LiDAR usage
  bool use_gpu_ = false;                ///< Enable GPU acceleration via CUDA
  bool use_simple_weights_ = false;     ///< Use simple weight calculation (binary matching)
  bool use_corners_ = use_lidar_;       ///< Enable corner feature matching
  bool use_planars_ = use_lidar_;       ///< Enable planar feature matching
  bool use_ground_plane_ = use_lidar_;  ///< Enable ground plane feature matching

  // GPU settings
  int gpu_block_dim_ = 16;  ///< CUDA block dimension
  int gpu_device_id_ = 0;   ///< CUDA device ID
};

/**
 * @struct LiDARCorrespondenceDiagnostics
 * @brief What the correspondence builder found in the last update (see LiDARMeasurementModelConfig)
 */
struct LiDARCorrespondenceDiagnostics
{
  size_t updates_ = 0;              ///< Updates with correspondences built so far
  CorrespondenceBuildStats build_;  ///< Per feature kind counters
  AssociationCheckStats check_;     ///< Empty when association_check_samples_ is 0
  Pose reference_pose_;             ///< Mean of the predicted particles, where the map was searched
  float spread_xy_ = 0.0f;          ///< Std dev of the predicted particles in x/y (combined) [m]
  float spread_yaw_ = 0.0f;         ///< Std dev of the predicted particles in yaw [rad]
  float build_time_ms_ = 0.0f;
  float check_time_ms_ = 0.0f;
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
 * match with features stored in the map. Supports both CPU and GPU execution.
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

  /**
   * @brief Destructor - cleans up GPU resources if used
   */
  ~LiDARMeasurementModel() override;

  /**
   * @brief Update current features for measurement
   * @param corners Current corner features
   * @param planars Current planar features
   * @param ground_points Current ground plane features
   */
  void updateFeatures(const std::vector<Corner>& corners, const std::vector<Planar>& planars, const std::vector<Point>& ground_points);

  /**
   * @brief Apply measurement model to all particles (CPU version)
   * @param particles Vector of particles to update weights
   */
  void applyMeasurementModel(std::vector<Particle>& particles) override;

  /**
   * @brief Apply measurement model using GPU acceleration
   * @param particles Vector of particles to update weights
   */
  void applyMeasurementModelGPU(std::vector<Particle>& particles);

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
  // CPU Implementation Methods
  // ========================================================================

  /**
   * @brief Calculate corner-based weight for a single particle (simple version)
   * @param particle Particle to evaluate
   * @param weight Output weight
   */
  void calculateCornerWeightSimple(const Particle& particle, float& weight);

  /**
   * @brief Calculate planar-based weight for a single particle (simple version)
   * @param particle Particle to evaluate
   * @param weight Output weight
   */
  void calculatePlanarWeightSimple(const Particle& particle, float& weight);

  /**
   * @brief Calculate corner-based weight with distance-based matching
   * @param particle Particle to evaluate
   * @param weight Output weight
   */
  void calculateCornerWeightDistance(const Particle& particle, float& weight);

  /**
   * @brief Calculate planar-based weight with distance-based matching
   * @param particle Particle to evaluate
   * @param weight Output weight
   */
  void calculatePlanarWeightDistance(const Particle& particle, float& weight);

  /**
   * @brief Calculate ground-plane-based weight with (... TODO documentate)
   * @param particle Particle to evaluate
   * @param weight Output weight
   */
  void calculateGroundPointsWeight(const Particle& particle, float& weight);

  // ========================================================================
  // GPU Support Methods
  // ========================================================================

  /**
   * @brief Initialize GPU resources
   * @return True if initialization successful
   */
  bool initializeGPU();

  /**
   * @brief Cleanup GPU resources
   */
  void cleanupGPU();

  /**
   * @brief Transfer particle data to GPU
   */
  void transferParticlesToGPU(const std::vector<Particle>& particles);

  /**
   * @brief Retrieve particle weights from GPU
   */
  void retrieveWeightsFromGPU(std::vector<Particle>& particles);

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

  // Computed normalizers (for non-simple weight calculation)
  float normalizer_corner_;        ///< Normalizer for corner weights
  float normalizer_planar_;        ///< Normalizer for planar weights
  float normalizer_ground_plane_;  ///< Normalizer for ground plane weights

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

  // GPU-related members (only allocated if GPU is enabled)
  // TODO (André Aguiar): is this needed???
  // struct GPUResources;
  // std::unique_ptr<GPUResources> gpu_resources_;  ///< GPU memory and resources
  bool gpu_initialized_;  ///< Flag indicating GPU initialization status
};

}  // namespace vineslam_core
