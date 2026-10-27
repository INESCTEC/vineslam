/**
 * @file particle_filter.h
 * @brief Core particle filter implementation for VineSLAM localization
 */

#pragma once

#include <vineslam_core/algorithms/localization/particle.h>
#include <vineslam_core/algorithms/localization/motion_models/odometry_motion_model_2d.h>
#include <vineslam_core/algorithms/localization/motion_models/odometry_motion_model_3d.h>
#include <vineslam_core/algorithms/localization/measurement_models/gnss_measurement_model.h>
#include <vineslam_core/algorithms/localization/measurement_models/imu_measurement_model.h>
#include <vineslam_core/algorithms/localization/resampling/systematic_resampling.h>
#include <vineslam_core/algorithms/localization/resampling/low_variance_resampling.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <vector>
#include <memory>
#include <functional>
#include <random>

namespace vineslam_core
{

// Forward declarations
class MeasurementModelBase;

/**
 * @brief Motion model type selection
 */
enum class MotionModelType
{
  ODOMETRY_2D,               ///< 2D odometry (x, y, yaw) with 3DOF noise
  ODOMETRY_3D,               ///< Full 3DOF odometry
  ODOMETRY_2D_IMU_ATTITUDE,  ///< 2D odometry (x, y, yaw) with roll/pitch set by the IMU attitude
};

/**
 * @brief Resampling algorithm selection
 */
enum class ResamplingType
{
  LOW_VARIANCE,  ///< Low variance
  SYSTEMATIC,    ///< Systematic resampling with adaptive features
};

/**
 * @brief Configuration for particle filter
 */
struct ParticleFilterConfig
{
  // ========== Particle Set Parameters ==========
  /** @brief Number of particles */
  size_t num_particles_ = 100;

  /** @brief Initial pose estimate */
  Pose initial_pose_ = Pose();

  /** @brief Initial pose uncertainty (std dev for each component) */
  Pose initial_uncertainty_ = Pose(0.2f, 0.2f, 0.1f, 0.02f, 0.02f, 0.05f);

  // ========== Motion Model Selection ==========
  /** @brief Type of motion model to use */
  MotionModelType motion_model_type_ = MotionModelType::ODOMETRY_2D;

  /** @brief 2D motion model configuration */
  OdometryMotionModel2DConfig motion_2d_config_;

  /** @brief 3D motion model configuration */
  OdometryMotionModel3DConfig motion_3d_config_;

  // ========== Resampling Configuration ==========
  /** @brief Type of resampling algorithm */
  ResamplingType resampling_type_ = ResamplingType::LOW_VARIANCE;

  /** @brief Systematic resampling configuration */
  SystematicResamplingConfig systematic_resampling_config_;

  // ========== Update Control ==========
  /** @brief Minimum translation to trigger update (meters) */
  float min_translation_update_ = 0.1f;

  /** @brief Minimum rotation to trigger update (radians) */
  float min_rotation_update_ = 0.05f;

  /** @brief Force update every N motion steps regardless of thresholds */
  int force_update_interval_ = 50;

  // ========== Random Seed ==========
  /** @brief Random seed for reproducibility (0 = use random seed) */
  unsigned int random_seed_ = 0;
};

/**
 * @brief Statistics from particle filter operation
 */
struct ParticleFilterStats
{
  /** @brief Current effective sample size */
  float effective_sample_size_ = 0.0f;

  /** @brief Whether last update triggered resampling */
  bool last_resampled_ = false;

  /** @brief Number of duplicate particles after resampling */
  int duplicate_particle_count_ = 0;

  /** @brief Total number of updates performed */
  size_t total_updates_ = 0;

  /** @brief Updates that resampled the particle set */
  size_t resample_count_ = 0;

  /** @brief Number of forced updates (due to interval) */
  size_t forced_updates_ = 0;

  /** @brief Current pose estimate */
  Pose estimated_pose_;

  /** @brief Pose uncertainty (covariance diagonal) */
  Pose pose_uncertainty_;

  /** @brief Maximum particle weight */
  float max_weight_ = 0.0f;

  /** @brief Minimum particle weight */
  float min_weight_ = 0.0f;

  /** @brief Weight variance */
  float weight_variance_ = 0.0f;
};

/**
 * @brief Core particle filter class
 *
 * Orchestrates motion prediction, measurement updates, and resampling.
 * Uses modular components for motion models, measurement models, and resampling.
 */
class ParticleFilter
{
public:
  /**
   * @brief Constructor with configuration
   *
   * @param config Particle filter configuration
   */
  explicit ParticleFilter(const ParticleFilterConfig& config = ParticleFilterConfig{});

  /**
   * @brief Initialize particle filter with pose
   *
   * @param initial_pose Initial robot pose
   * @param initial_uncertainty Optional uncertainty override
   */
  void initialize(const Pose& initial_pose, const Pose* initial_uncertainty = nullptr);

  /**
   * @brief Predict step: apply motion model to all particles
   *
   * @param odometry_increment Odometry measurement since last update
   */
  void predict(const Pose& odometry_increment);

  /**
   * @brief Predict step with roll/pitch observed by the IMU
   *
   * With MotionModelType::ODOMETRY_2D_IMU_ATTITUDE, roll/pitch of every particle are set to
   * the given attitude (see OdometryMotionModel2D::applyMotionModelWithAttitude). With any
   * other motion model type the attitude is ignored and this is equivalent to predict().
   *
   * @param odometry_increment Odometry measurement since last update
   * @param roll IMU roll [rad]
   * @param pitch IMU pitch [rad]
   */
  void predict(const Pose& odometry_increment, float roll, float pitch);

  /**
   * @brief Update step: apply measurement models and resample if needed
   *
   * This is where measurement models are applied to compute particle weights.
   * Call this after adding all measurement models for the current timestep.
   *
   * @param force_update Force update regardless of motion thresholds
   * @return true if update was performed, false if skipped due to thresholds
   */
  bool update(bool force_update = false);

  /**
   * @brief Shift every particle by the same increment (deterministic observation, e.g. the ground)
   *
   * Adds delta to x, y, z, roll, pitch and yaw of each particle (angles wrapped) and updates its
   * transform. Weights and the spread of the particle set are unchanged.
   */
  void shiftParticles(const Pose& delta);

  /**
   * @brief Rigid correction of the particle set in the map frame (pose graph re-anchoring)
   *
   * Every particle is rotated by dyaw about the pivot position and translated by (dx, dy, dz);
   * its yaw increases by dyaw, roll and pitch are unchanged. The spread of the set is preserved.
   */
  void applyRigidCorrection(const Pose& pivot, float dx, float dy, float dz, float dyaw);

  /**
   * @brief 6-DoF rigid correction of the particle set in the map frame (scan-to-map, v3 S3)
   *
   * Every particle T_i becomes (T_to T_from^-1) T_i: a particle at `from` ends at `to`, the others
   * keep their pose relative to it, so the spread of the set is preserved.
   */
  void applyCorrection(const Pose& from, const Pose& to);

  /**
   * @brief Add measurement model for current update cycle
   *
   * @param measurement_model Shared pointer to measurement model
   * @note All added models are applied during next update() call, then cleared
   */
  void addMeasurementModel(std::shared_ptr<MeasurementModelBase> measurement_model);

  /**
   * @brief Clear all measurement models
   */
  void clearMeasurementModels();

  /**
   * @brief Get current pose estimate (mean of particles)
   *
   * @return Estimated robot pose
   */
  Pose getEstimatedPose() const;

  /**
   * @brief Get current pose estimate (best of particles)
   *
   * @return Estimated robot pose using best particle
   */
  Pose getBestParticlePose() const;

  /**
   * @brief Get pose estimate with uncertainty
   *
   * @param pose Output: estimated pose
   * @param uncertainty Output: pose uncertainty (diagonal covariance)
   */
  void getEstimatedPoseWithUncertainty(Pose& pose, Pose& uncertainty) const;

  /**
   * @brief Get copy of all particles
   *
   * @return Vector of current particles
   */
  std::vector<Particle> getParticles() const;

  /**
   * @brief Get const reference to particles (for efficiency)
   *
   * @return Const reference to particle vector
   */
  const std::vector<Particle>& getParticlesRef() const;

  /**
   * @brief Get current filter statistics
   *
   * @return Statistics structure
   */
  ParticleFilterStats getStats() const;

  /**
   * @brief Update configuration
   *
   * @param config New configuration
   * @note This will reinitialize components and may reset particles
   */
  void updateConfig(const ParticleFilterConfig& config);

  /**
   * @brief Get current configuration
   *
   * @return Current configuration
   */
  ParticleFilterConfig getConfig() const;

  /**
   * @brief Reset particle filter
   *
   * @param new_pose New initial pose
   * @param new_uncertainty Optional new uncertainty
   */
  void reset(const Pose& new_pose, const Pose* new_uncertainty = nullptr);

  /**
   * @brief Check if particle filter is initialized
   *
   * @return true if initialized and ready for operation
   */
  bool isInitialized() const;

private:
  /** @brief Configuration */
  ParticleFilterConfig config_;

  /** @brief Particle set */
  std::vector<Particle> particles_;

  /** @brief Motion models */
  std::unique_ptr<OdometryMotionModel2D> motion_model_2d_;
  std::unique_ptr<OdometryMotionModel3D> motion_model_3d_;

  /** @brief Resampling algorithms */
  std::unique_ptr<SystematicResampling> systematic_resampler_;
  std::unique_ptr<LowVarianceResampling> low_variance_resampler_;

  /** @brief Measurement models for current update cycle */
  std::vector<std::shared_ptr<MeasurementModelBase>> measurement_models_;

  /** @brief Initialization flag */
  bool initialized_ = false;

  /** @brief Last update pose (for motion thresholds) */
  Pose last_update_pose_;

  /** @brief Motion step counter */
  int motion_step_count_ = 0;

  /** @brief Statistics */
  mutable ParticleFilterStats stats_;

  /** @brief Generator of sampleNormal(): random_seed_, or a random seed when it is 0 */
  mutable std::mt19937 generator_;

  /** @brief Seeds generator_ from config_.random_seed_ (0 = random) */
  void seedGenerator();

  /**
   * @brief Initialize particles around initial pose with uncertainty
   *
   * @param initial_pose Center pose
   * @param uncertainty Uncertainty in each dimension
   */
  void initializeParticles(const Pose& initial_pose, const Pose& uncertainty);

  /**
   * @brief Initialize motion model components
   */
  void initializeMotionModels();

  /**
   * @brief Initialize resampling components
   */
  void initializeResamplingAlgorithms();

  /**
   * @brief Apply all measurement models to compute particle weights
   */
  void applyMeasurementModels();

  /**
   * @brief Normalize particle weights
   *
   * @return true if normalization successful
   */
  bool normalizeWeights();

  /**
   * @brief Perform resampling using selected algorithm
   *
   * @return true if resampling was performed
   */
  bool performResampling();

  /**
   * @brief Check if update should be performed based on motion thresholds
   *
   * @param current_pose Current robot pose
   * @return true if update should be triggered
   */
  bool shouldTriggerUpdate(const Pose& current_pose) const;

  /**
   * @brief Update statistics
   */
  void updateStats() const;

  /**
   * @brief Calculate pose estimate from particles
   *
   * @param pose Output: mean pose
   * @param uncertainty Output: pose uncertainty
   */
  void calculatePoseEstimate(Pose& pose, Pose& uncertainty) const;

  /**
   * @brief Sample from normal distribution
   *
   * @param mean Mean value
   * @param std_dev Standard deviation
   * @return Random sample
   */
  float sampleNormal(float mean, float std_dev) const;
};

}  // namespace vineslam_core
