/**
 * @file systematic_resampling.h
 * @brief Systematic resampling implementation for particle filters
 */

#pragma once

#include <vineslam_core/algorithms/localization/particle.h>

#include <vector>
#include <random>

namespace vineslam_core
{

/**
 * @brief Configuration for systematic resampling
 */
struct SystematicResamplingConfig
{
  /** @brief Minimum effective sample size ratio before triggering resample */
  float eff_sample_size_threshold_ = 0.5f;

  /** @brief Random seed for reproducibility (0 = use random seed) */
  unsigned int random_seed_ = 0;

  /** @brief Enable adaptive resampling based on effective sample size */
  bool adaptive_resampling_ = true;
};

/**
 * @brief Systematic resampling for particle filters
 *
 * Implements systematic resampling algorithm which:
 * - Maintains particle diversity better than multinomial resampling
 * - Has lower computational complexity O(N) vs O(N log N)
 * - Provides deterministic spacing between samples
 * - Supports adaptive resampling based on effective sample size
 */
class SystematicResampling
{
public:
  /**
   * @brief Constructor with configuration
   *
   * @param config Resampling configuration parameters
   */
  explicit SystematicResampling(const SystematicResamplingConfig& config = SystematicResamplingConfig{});

  /**
   * @brief Perform systematic resampling on particle set
   *
   * @param particles Vector of particles (weights must be normalized)
   * @return true if resampling was performed, false if skipped
   */
  bool resample(std::vector<Particle>& particles);

  /**
   * @brief Force resampling regardless of effective sample size
   *
   * @param particles Vector of particles (weights must be normalized)
   */
  void forceResample(std::vector<Particle>& particles);

  /**
   * @brief Calculate effective sample size
   *
   * @param particles Vector of particles with normalized weights
   * @return Effective sample size (higher is better)
   */
  static float calculateEffectiveSampleSize(const std::vector<Particle>& particles);

  /**
   * @brief Check if weights are properly normalized
   *
   * @param particles Vector of particles
   * @param tolerance Tolerance for normalization check
   * @return true if weights sum to approximately 1.0
   */
  static bool areWeightsNormalized(const std::vector<Particle>& particles, float tolerance = 1e-6f);

  /**
   * @brief Normalize particle weights to sum to 1.0
   *
   * @param particles Vector of particles to normalize
   * @return true if normalization successful, false if all weights were zero
   */
  static bool normalizeWeights(std::vector<Particle>& particles);

  /**
   * @brief Update configuration
   *
   * @param config New configuration parameters
   */
  void updateConfig(const SystematicResamplingConfig& config);

  /**
   * @brief Get current configuration
   *
   * @return Current configuration
   */
  SystematicResamplingConfig getConfig() const;

  /**
   * @brief Get statistics from last resampling operation
   *
   * @param eff_sample_size Output: effective sample size before resampling
   * @param resampled Output: whether resampling was performed
   * @param duplicate_count Output: number of duplicated particles
   */
  void getLastResamplingStats(float& eff_sample_size, bool& resampled, int& duplicate_count) const;

private:
  /** @brief Configuration parameters */
  SystematicResamplingConfig config_;

  /** @brief Random number generator */
  mutable std::mt19937 generator_;

  /** @brief Uniform distribution [0,1) */
  mutable std::uniform_real_distribution<float> uniform_dist_;

  // Statistics from last resampling
  mutable float last_eff_sample_size_ = 0.0f;
  mutable bool last_resampled_ = false;
  mutable int last_duplicate_count_ = 0;

  /**
   * @brief Internal systematic resampling implementation
   *
   * @param particles Vector of particles with normalized weights
   */
  void performSystematicResampling(std::vector<Particle>& particles);

  /**
   * @brief Count number of unique particles after resampling
   *
   * @param indices Resampling indices
   * @return Number of duplicated particles
   */
  int countDuplicates(const std::vector<size_t>& indices) const;
};

}  // namespace vineslam_core
