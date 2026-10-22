/**
 * @file odometry_motion_model_2d.h
 * @brief 2D odometry motion model for particle filter
 */

#pragma once

#include <vineslam_core/algorithms/localization/particle.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <vector>
#include <random>

namespace vineslam_core
{

/**
 * @brief Configuration parameters for 2D odometry motion model
 *
 * Noise parameters control how odometry uncertainty propagates to particle poses.
 * Higher values mean more uncertainty/spreading of particles.
 */
struct OdometryMotionModel2DConfig
{
  // ========== Translation Noise ==========
  /** @brief Noise in X direction per unit translation distance */
  float sigma_xx_ = 0.02f;

  /** @brief Noise in Y direction per unit translation distance */
  float sigma_yy_ = 0.02f;

  /** @brief Additional Y noise per unit rotation (drift during turns) */
  float sigma_xy_ = 0.01f;

  // ========== Rotation Noise ==========
  /** @brief Rotation noise per unit rotation */
  float sigma_yaw_yaw_ = 0.02f;

  /** @brief Additional x/y noise per unit rotation [m/rad] (despite the name, it does not act on yaw) */
  float sigma_yaw_trans_ = 0.01f;

  /** @brief Yaw noise per meter travelled [rad/m]: keeps yaw uncertainty when driving straight (0 = v2) */
  float sigma_yaw_per_m_ = 0.0f;

  // ========== Z-axis Parameters ==========
  /** @brief Fixed Z noise (for rough terrain) */
  float sigma_zz_ = 0.01f;

  /** @brief Roll noise per unit translation */
  float sigma_roll_ = 0.005f;

  /** @brief Pitch noise per unit translation */
  float sigma_pitch_ = 0.005f;

  // ========== IMU Attitude Mode (applyMotionModelWithAttitude) ==========
  /** @brief Std dev of roll/pitch around the IMU attitude [rad] */
  float sigma_attitude_ = 0.01f;

  /** @brief Std dev of z noise per meter travelled [m/m] */
  float sigma_z_per_m_ = 0.02f;

  // ========== Random Seed ==========
  /** @brief Seed for random number generation (0 = use random seed) */
  unsigned int random_seed_ = 0;
};

/**
 * @brief 2D odometry motion model for wheeled robots
 *
 * This motion model takes 2D odometry increments (x, y, yaw) and propagates
 * them to full 6DOF particle poses with appropriate noise modeling.
 *
 * The model assumes:
 * - Primary motion is planar (x, y, yaw)
 * - Z, roll, pitch have smaller noise components
 * - Noise scales with distance traveled and rotation magnitude
 */
class OdometryMotionModel2D
{
public:
  /**
   * @brief Constructor with configuration
   *
   * @param config Motion model parameters
   */
  explicit OdometryMotionModel2D(const OdometryMotionModel2DConfig& config = OdometryMotionModel2DConfig{});

  /**
   * @brief Apply motion model to all particles
   *
   * @param odometry_increment 2D pose increment from odometry (x, y, yaw)
   * @param particles Vector of particles to update (modified in-place)
   */
  void applyMotionModel(const Pose& odometry_increment, std::vector<Particle>& particles);

  /**
   * @brief Apply motion model to single particle
   *
   * @param odometry_increment 2D pose increment from odometry
   * @param particle Single particle to update
   */
  void applyMotionModel(const Pose& odometry_increment, Particle& particle);

  /**
   * @brief Apply the 2D odometry motion model with roll/pitch observed by the IMU
   *
   * x, y and yaw are propagated and perturbed exactly as in applyMotionModel(). Roll and
   * pitch are not propagated: they are set to the IMU attitude plus N(0, sigma_attitude_),
   * so they cannot random-walk. The body-frame translation is applied with the particle's
   * new attitude, so z follows slopes; z noise is proportional to the distance travelled.
   *
   * @param odometry_increment Body-frame increment (x, y, yaw used; z, roll, pitch ignored)
   * @param roll IMU roll [rad]
   * @param pitch IMU pitch [rad]
   * @param particles Particles to update
   */
  void applyMotionModelWithAttitude(const Pose& odometry_increment, float roll, float pitch, std::vector<Particle>& particles);

  /**
   * @brief Update configuration parameters
   *
   * @param config New configuration
   */
  void updateConfig(const OdometryMotionModel2DConfig& config);

  /**
   * @brief Get current configuration
   *
   * @return Current motion model configuration
   */
  OdometryMotionModel2DConfig getConfig() const;

  /**
   * @brief Reset random number generator with new seed
   *
   * @param seed New random seed (0 = use random seed)
   */
  void resetRandomGenerator(unsigned int seed = 0);

private:
  /** @brief Motion model configuration */
  OdometryMotionModel2DConfig config_;

  /** @brief Random number generator */
  mutable std::mt19937 generator_;

  /** @brief Normal distribution for sampling noise */
  mutable std::normal_distribution<float> normal_dist_;

  /**
   * @brief Sample from zero-mean Gaussian distribution
   *
   * @param sigma Standard deviation
   * @return Random sample
   */
  float sampleGaussian(float sigma) const;

  /**
   * @brief Compute noise parameters based on motion
   *
   * @param odometry_increment The odometry increment
   * @param translation_dist Output: translation distance
   * @param rotation_magnitude Output: absolute rotation
   */
  void computeMotionMetrics(const Pose& odometry_increment, float& translation_dist, float& rotation_magnitude) const;

  /**
   * @brief Generate noise pose based on motion and configuration
   *
   * @param translation_dist Distance traveled
   * @param rotation_magnitude Absolute rotation
   * @return Noise pose to add to particle
   */
  Pose generateNoisePose(float translation_dist, float rotation_magnitude) const;
};

}  // namespace vineslam_core
