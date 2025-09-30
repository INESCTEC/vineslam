/**
 * @file particle.h
 * @brief Particle structure for particle filter-based localization
 */

#pragma once

#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/tf.h>

namespace vineslam_core
{

/**
 * @brief Single particle in the particle filter
 *
 * Represents a hypothesis of the robot's state (pose) with associated weight.
 * Each particle maintains current and previous poses for motion model predictions.
 *
 * @note This structure is kept lightweight for performance in particle filter operations
 */
struct Particle
{
  /**
   * @brief Default constructor
   *
   * Initializes particle with identity pose and zero weight
   */
  Particle();

  /**
   * @brief Constructor with ID and pose
   *
   * @param id Unique identifier for the particle
   * @param pose Initial pose of the particle
   * @param weight Initial weight (defaults to 1.0)
   */
  Particle(int id, const Pose& pose, float weight = 1.0f);

  /**
   * @brief Copy constructor
   */
  Particle(const Particle& other) = default;

  /**
   * @brief Assignment operator
   */
  Particle& operator=(const Particle& other) = default;

  // ========== State Variables ==========

  /** @brief Unique particle identifier */
  int id_ = -1;

  /** @brief Current pose estimate */
  Pose pose_;

  /** @brief Current transformation matrix (derived from pose_) */
  Tf transform_;

  /** @brief Particle weight [0.0, 1.0] */
  float weight_ = 0.0f;

  // ========== Previous State (for motion prediction) ==========

  /** @brief Previous pose (used in motion model) */
  Pose previous_pose_;

  /** @brief Previous transformation matrix */
  Tf previous_transform_;

  // ========== Utility Methods ==========

  /**
   * @brief Update transformation matrix from current pose
   *
   * Should be called whenever pose_ is modified to keep transform_ synchronized
   */
  void updateTransform();

  /**
   * @brief Store current state as previous state
   *
   * Copies current pose/transform to previous state variables.
   * Typically called before applying motion model.
   */
  void storePreviousState();

  /**
   * @brief Apply pose increment to particle
   *
   * @param pose_increment The pose change to apply
   * @param store_previous Whether to store current state as previous before updating
   */
  void applyPoseIncrement(const Pose& pose_increment, bool store_previous = true);

  /**
   * @brief Apply transformation increment to particle
   *
   * @param transform_increment The transformation to apply
   * @param store_previous Whether to store current state as previous before updating
   */
  void applyTransformIncrement(const Tf& transform_increment, bool store_previous = true);

  /**
   * @brief Reset particle to identity state
   *
   * Sets pose to origin, weight to 0, and clears previous state
   */
  void reset();

  /**
   * @brief Check if particle is valid
   *
   * @return true if particle has valid pose and non-negative weight
   */
  bool isValid() const;

  /**
   * @brief Get squared distance to another particle's pose
   *
   * @param other The other particle
   * @return Squared Euclidean distance between poses
   */
  float squaredDistanceTo(const Particle& other) const;

  /**
   * @brief Get 2D distance to another particle (ignoring Z)
   *
   * @param other The other particle
   * @return 2D Euclidean distance between poses
   */
  float distance2DTo(const Particle& other) const;

  // ========== Debugging/Logging ==========

  /**
   * @brief Get string representation of particle
   *
   * @return Human-readable string with particle ID, pose, and weight
   */
  std::string toString() const;

  /**
   * @brief Print particle information to console
   *
   * @param prefix Optional prefix for the output line
   */
  void print(const std::string& prefix = "") const;
};

}  // namespace vineslam_core
