/**
 * @file gaussian.hp
 * @brief Definition of the Gaussian template struct for mean and covariance representation.
 */

#pragma once

#include <cmath>
#include <iostream>

namespace vineslam_core
{

/**
 * @brief Generic Gaussian structure with templated mean and covariance types.
 *
 * This template allows flexibility:
 * - T1: Type representing the mean (e.g., Point, Pose, float).
 * - T2: Type representing the standard deviation or covariance (e.g., Point, float).
 */
template <typename T1, typename T2>
struct Gaussian
{
  /**
   * @brief Default constructor. Leaves members uninitialized.
   */
  Gaussian() = default;

  /**
   * @brief Default destructor.
   */
  ~Gaussian() = default;

  /**
   * @brief Construct Gaussian with mean and standard deviation.
   * @param m_mean Mean value.
   * @param m_stdev Standard deviation or covariance.
   */
  Gaussian(const T1& m_mean, const T2& m_stdev) : mean_(m_mean), stdev_(m_stdev), theta_(0.f)
  {
  }

  /**
   * @brief Construct Gaussian with mean, standard deviation, and orientation angle.
   * @param m_mean Mean value.
   * @param m_stdev Standard deviation or covariance.
   * @param m_theta Orientation angle (radians).
   */
  Gaussian(const T1& m_mean, const T2& m_stdev, const float& m_theta) : mean_(m_mean), stdev_(m_stdev), theta_(m_theta)
  {
  }

  /// Mean value
  T1 mean_{};

  /// Standard deviation or covariance
  T2 stdev_{};

  /// Optional orientation (radians)
  float theta_{};
};

}  // namespace vineslam_core
