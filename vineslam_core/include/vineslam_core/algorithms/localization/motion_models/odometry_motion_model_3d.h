#pragma once

#include <vineslam_core/algorithms/localization/particle.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <vector>
#include <random>

/**
 * @file odometry_motion_model_6d.h
 * @brief 3D odometry motion model for particle filter
 * @author VineSLAM Team
 * @date 2025
 */

namespace vineslam_core
{

/**
 * @brief Configuration parameters for 3D odometry motion model
 *
 * Each pose component gets independent noise parameters that scale
 * with the magnitude of motion in that dimension.
 */
struct OdometryMotionModel3DConfig
{
  // ========== Translation Noise Parameters ==========
  /** @brief X translation noise per unit X motion */
  float sigma_xx_ = 0.02f;

  /** @brief Y translation noise per unit Y motion */
  float sigma_yy_ = 0.02f;

  /** @brief Z translation noise per unit Z motion */
  float sigma_zz_ = 0.02f;

  // ========== Cross-coupling Translation Noise ==========
  /** @brief X noise induced by Y motion */
  float sigma_xy_ = 0.005f;

  /** @brief X noise induced by Z motion */
  float sigma_xz_ = 0.005f;

  /** @brief Y noise induced by Z motion */
  float sigma_yz_ = 0.005f;

  // ========== Rotation Noise Parameters ==========
  /** @brief Roll noise per unit roll motion */
  float sigma_roll_roll_ = 0.01f;

  /** @brief Pitch noise per unit pitch motion */
  float sigma_pitch_pitch_ = 0.01f;

  /** @brief Yaw noise per unit yaw motion */
  float sigma_yaw_yaw_ = 0.01f;

  // ========== Cross-coupling Rotation Noise ==========
  /** @brief Roll noise induced by pitch motion */
  float sigma_roll_pitch_ = 0.005f;

  /** @brief Roll noise induced by yaw motion */
  float sigma_roll_yaw_ = 0.003f;

  /** @brief Pitch noise induced by yaw motion */
  float sigma_pitch_yaw_ = 0.003f;

  // ========== Translation-Rotation Coupling ==========
  /** @brief Translation noise induced by rotation */
  float sigma_trans_rot_ = 0.01f;

  /** @brief Rotation noise induced by translation */
  float sigma_rot_trans_ = 0.005f;

  // ========== Random Seed ==========
  /** @brief Seed for random number generation (0 = use random seed) */
  unsigned int random_seed_ = 0;
};

/**
 * @brief 3D odometry motion model for full 3DOF robots
 *
 * This motion model takes full 3DOF odometry increments (x, y, z, roll, pitch, yaw)
 * and propagates them to particle poses with comprehensive noise modeling.
 *
 * The model includes:
 * - Independent noise for each DOF proportional to motion magnitude
 * - Cross-coupling terms (e.g., yaw motion inducing roll/pitch drift)
 * - Translation-rotation coupling effects
 * - Support for aerial/underwater vehicles or advanced ground robots
 */
class OdometryMotionModel3D
{
public:
  /**
   * @brief Constructor with configuration
   *
   * @param config Motion model parameters
   */
  explicit OdometryMotionModel3D(const OdometryMotionModel3DConfig& config = OdometryMotionModel3DConfig{});

  /**
   * @brief Apply motion model to all particles
   *
   * @param odometry_increment 3DOF pose increment from odometry
   * @param particles Vector of particles to update (modified in-place)
   */
  void applyMotionModel(const Pose& odometry_increment, std::vector<Particle>& particles);

  /**
   * @brief Apply motion model to single particle
   *
   * @param odometry_increment 3DOF pose increment from odometry
   * @param particle Single particle to update
   */
  void applyMotionModel(const Pose& odometry_increment, Particle& particle);

  /**
   * @brief Update configuration parameters
   *
   * @param config New configuration
   */
  void updateConfig(const OdometryMotionModel3DConfig& config);

  /**
   * @brief Get current configuration
   *
   * @return Current motion model configuration
   */
  OdometryMotionModel3DConfig getConfig() const;

  /**
   * @brief Reset random number generator with new seed
   *
   * @param seed New random seed (0 = use random seed)
   */
  void resetRandomGenerator(unsigned int seed = 0);

private:
  /** @brief Motion model configuration */
  OdometryMotionModel3DConfig config_;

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
   * @brief Generate comprehensive noise pose based on 3DOF motion
   *
   * @param odometry_increment The full 3DOF motion increment
   * @return Noise pose incorporating all coupling effects
   */
  Pose generateNoisePose(const Pose& odometry_increment) const;

  /**
   * @brief Calculate translation distance magnitude
   *
   * @param odometry_increment Odometry increment
   * @return 3D translation distance
   */
  float calculateTranslationDistance(const Pose& odometry_increment) const;

  /**
   * @brief Calculate rotation magnitude
   *
   * @param odometry_increment Odometry increment
   * @return Combined rotation magnitude
   */
  float calculateRotationMagnitude(const Pose& odometry_increment) const;
};

}  // namespace vineslam_core
