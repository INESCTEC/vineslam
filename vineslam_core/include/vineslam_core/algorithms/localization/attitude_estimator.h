/**
 * @file attitude_estimator.h
 * @brief Roll/pitch estimation from gyroscope and accelerometer (complementary filter)
 */

#pragma once

#include <Eigen/Dense>

namespace vineslam_core
{

/**
 * @brief Configuration for the attitude estimator
 */
struct AttitudeEstimatorConfig
{
  /** @brief Time constant of the accelerometer correction [s] (larger = trust gyro longer) */
  double time_constant_ = 1.5;

  /** @brief Max relative deviation of |accel| from the reference gravity norm to apply a correction */
  double max_gravity_norm_deviation_ = 0.05;

  /** @brief Max angular rate norm [rad/s] to update the reference gravity norm */
  double max_rate_for_gravity_norm_ = 0.02;

  /** @brief Time constant of the reference gravity norm update [s] */
  double gravity_norm_time_constant_ = 10.0;

  /** @brief Max accepted time step [s]; larger gaps re-initialize from the accelerometer */
  double max_dt_ = 0.5;
};

/**
 * @brief Estimates roll and pitch of the robot body from IMU data
 *
 * Complementary filter on the gravity ("up") direction expressed in the body frame:
 * - propagated with the gyroscope (unaffected by linear accelerations, drifts slowly);
 * - corrected towards the measured specific force with time constant time_constant_, only
 *   when its norm is close to the reference gravity norm (i.e. no significant linear
 *   acceleration). The reference norm is learned online while the robot is not rotating,
 *   so accelerometer scale errors do not disable the correction.
 *
 * Inputs must already be expressed in the body (base_link) frame. Known kinematic
 * accelerations (e.g. centripetal v*w from odometry) can be passed to be removed from the
 * specific force before the correction. Yaw is not observable and is not estimated.
 *
 * Angles follow REP-103 (roll about x, pitch about y, positive pitch = nose down).
 */
class AttitudeEstimator
{
public:
  explicit AttitudeEstimator(const AttitudeEstimatorConfig& config = AttitudeEstimatorConfig());

  /**
   * @brief Process one IMU sample
   * @param timestamp Sample time [s]
   * @param gyro Angular rate in the body frame [rad/s]
   * @param accel Specific force in the body frame [m/s^2] (reads +g upwards at rest)
   * @param kinematic_accel Known body-frame acceleration to remove from accel [m/s^2]
   */
  void update(double timestamp, const Eigen::Vector3d& gyro, const Eigen::Vector3d& accel, const Eigen::Vector3d& kinematic_accel = Eigen::Vector3d::Zero());

  /** @brief Whether at least one sample was processed */
  bool isInitialized() const;

  /** @brief Roll [rad] */
  double roll() const;

  /** @brief Pitch [rad] */
  double pitch() const;

  /** @brief Unit gravity "up" direction in the body frame */
  const Eigen::Vector3d& up() const;

  /** @brief Reference gravity norm learned online [m/s^2] */
  double gravityNorm() const;

  /** @brief Whether the last sample was used to correct the attitude */
  bool lastSampleCorrected() const;

  void reset();

private:
  void initialize(double timestamp, const Eigen::Vector3d& accel);

  AttitudeEstimatorConfig config_;
  bool initialized_ = false;
  bool last_corrected_ = false;
  double last_timestamp_ = 0.0;
  double gravity_norm_ = 0.0;
  Eigen::Vector3d up_ = Eigen::Vector3d::UnitZ();
};

}  // namespace vineslam_core
