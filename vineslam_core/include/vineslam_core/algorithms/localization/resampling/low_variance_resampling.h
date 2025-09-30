/**
 * @file low_variance_resampling.h
 * @brief Low variance resampling
 */

#pragma once

#include <vineslam_core/algorithms/localization/particle.h>

#include <vector>
#include <random>

namespace vineslam_core
{

/**
 * @brief Low variance resampling
 *
 * Low variance resampling is equivalent to systematic resampling but with slightly
 * different implementation approach.
 */
class LowVarianceResampling
{
public:
  /**
   * @brief Constructor
   */
  LowVarianceResampling();

  /**
   * @brief Perform low variance resampling
   *
   * @param particles Vector of particles with weights (does NOT need to be normalized)
   */
  void resample(std::vector<Particle>& particles);

  /**
   * @brief Set random seed for reproducibility
   *
   * @param seed Random seed (0 = use system time)
   */
  void setSeed(unsigned int seed = 0);

private:
  /** @brief Random number generator state */
  mutable unsigned int seed_state_;

  /**
   * @brief Generate random number [0,1) using drand48 equivalent
   *
   * @return Random float in [0,1)
   */
  float generateRandom() const;
};

}  // namespace vineslam_core
