/**
 * @file lidar_measurement_model.h
 * @brief LiDAR-based measurement model for particle filter localization
 *
 * Implements weight calculation using corner and planar features with both
 * CPU and GPU (CUDA) implementations for performance optimization.
 */

#pragma once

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
  // Feature matching parameters
  float sigma_corner_matching_ = 0.1f;        ///< Standard deviation for corner matching
  float sigma_planar_matching_ = 0.1f;        ///< Standard deviation for planar matching
  float sigma_ground_plane_matching_ = 0.1f;  ///< Standard deviation for ground points matching
  float simple_weight_factor_ = 20.0f;        ///< Factor for simple weight calculation
  float max_correspondence_dist_ = 0.5f;      ///< Maximum distance for feature correspondence
  int search_radius_cells_ = 0;               ///< Map cells searched around each feature: 0 = its own cell only (v2), 1 = 3x3x3 neighbourhood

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

  // GPU-related members (only allocated if GPU is enabled)
  // TODO (André Aguiar): is this needed???
  // struct GPUResources;
  // std::unique_ptr<GPUResources> gpu_resources_;  ///< GPU memory and resources
  bool gpu_initialized_;  ///< Flag indicating GPU initialization status
};

}  // namespace vineslam_core
