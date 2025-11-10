#include <vineslam_core/algorithms/localization/resampling/systematic_resampling.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>

namespace vineslam_core
{

SystematicResampling::SystematicResampling(const SystematicResamplingConfig& config) : config_(config), generator_(), uniform_dist_(0.0f, 1.0f)
{
  if (config_.random_seed_ == 0)
  {
    std::random_device rd;
    generator_.seed(rd());
  }
  else
  {
    generator_.seed(config_.random_seed_);
  }
}

bool SystematicResampling::resample(std::vector<Particle>& particles)
{
  if (particles.empty())
  {
    last_resampled_ = false;
    return false;
  }

  // Calculate effective sample size
  last_eff_sample_size_ = calculateEffectiveSampleSize(particles);
  float eff_sample_ratio = last_eff_sample_size_ / static_cast<float>(particles.size());

  // Check if resampling is needed (adaptive resampling)
  bool should_resample = true;
  if (config_.adaptive_resampling_)
  {
    should_resample = (eff_sample_ratio < config_.eff_sample_size_threshold_);
  }

  if (should_resample)
  {
    performSystematicResampling(particles);
    last_resampled_ = true;
  }
  else
  {
    last_resampled_ = false;
    last_duplicate_count_ = 0;
  }

  return last_resampled_;
}

void SystematicResampling::forceResample(std::vector<Particle>& particles)
{
  if (particles.empty())
  {
    return;
  }

  last_eff_sample_size_ = calculateEffectiveSampleSize(particles);
  performSystematicResampling(particles);
  last_resampled_ = true;
}

float SystematicResampling::calculateEffectiveSampleSize(const std::vector<Particle>& particles)
{
  if (particles.empty())
  {
    return 0.0f;
  }

  // ESS = 1 / sum(w_i^2) where w_i are normalized weights
  float sum_squared_weights = 0.0f;
  for (const auto& particle : particles)
  {
    sum_squared_weights += particle.weight_ * particle.weight_;
  }

  if (sum_squared_weights <= 0.0f)
  {
    return 0.0f;
  }

  return 1.0f / sum_squared_weights;
}

bool SystematicResampling::areWeightsNormalized(const std::vector<Particle>& particles, float tolerance)
{
  if (particles.empty())
  {
    return true;
  }

  float weight_sum = 0.0f;
  for (const auto& particle : particles)
  {
    weight_sum += particle.weight_;
  }

  return std::abs(weight_sum - 1.0f) <= tolerance;
}

bool SystematicResampling::normalizeWeights(std::vector<Particle>& particles)
{
  if (particles.empty())
  {
    return true;
  }

  // Calculate sum of weights
  float weight_sum = 0.0f;
  for (const auto& particle : particles)
  {
    weight_sum += particle.weight_;
  }

  // Check for valid sum
  if (weight_sum <= 0.0f || !std::isfinite(weight_sum))
  {
    // All weights are zero or invalid - set uniform weights
    float uniform_weight = 1.0f / static_cast<float>(particles.size());
    for (auto& particle : particles)
    {
      particle.weight_ = uniform_weight;
    }
    return false;  // Indicate that weights were invalid
  }

  // Normalize weights
  for (auto& particle : particles)
  {
    particle.weight_ /= weight_sum;
  }

  return true;
}

void SystematicResampling::updateConfig(const SystematicResamplingConfig& config)
{
  config_ = config;

  // Reset random generator if seed changed
  if (config_.random_seed_ == 0)
  {
    std::random_device rd;
    generator_.seed(rd());
  }
  else
  {
    generator_.seed(config_.random_seed_);
  }
}

SystematicResamplingConfig SystematicResampling::getConfig() const
{
  return config_;
}

void SystematicResampling::getLastResamplingStats(float& eff_sample_size, bool& resampled, int& duplicate_count) const
{
  eff_sample_size = last_eff_sample_size_;
  resampled = last_resampled_;
  duplicate_count = last_duplicate_count_;
}

void SystematicResampling::performSystematicResampling(std::vector<Particle>& particles)
{
  const size_t N = particles.size();

  // Ensure weights are normalized
  if (!areWeightsNormalized(particles))
  {
    normalizeWeights(particles);
  }

  // Build cumulative weight distribution
  std::vector<float> cumulative_weights(N);
  cumulative_weights[0] = particles[0].weight_;
  for (size_t i = 1; i < N; ++i)
  {
    cumulative_weights[i] = cumulative_weights[i - 1] + particles[i].weight_;
  }

  // Generate systematic samples
  std::vector<size_t> indices(N);
  float interval = 1.0f / static_cast<float>(N);
  float initial_offset = uniform_dist_(generator_) * interval;

  for (size_t i = 0; i < N; ++i)
  {
    float target = initial_offset + static_cast<float>(i) * interval;

    // Find index using binary search (more efficient than linear search)
    auto it = std::lower_bound(cumulative_weights.begin(), cumulative_weights.end(), target);
    size_t index = std::distance(cumulative_weights.begin(), it);

    // Ensure index is within bounds (handle floating point precision issues)
    if (index >= N)
    {
      index = N - 1;
    }

    indices[i] = index;
  }

  // Count duplicates for statistics
  last_duplicate_count_ = static_cast<int>(N) - static_cast<int>(countDuplicates(indices));

  // Create new particle set based on indices
  std::vector<Particle> resampled_particles(N);
  for (size_t i = 0; i < N; ++i)
  {
    resampled_particles[i] = particles[indices[i]];

    // Reset weight to uniform (1/N) after resampling
    resampled_particles[i].weight_ = 1.0f / static_cast<float>(N);

    // Update particle ID to maintain uniqueness
    resampled_particles[i].id_ = static_cast<int>(i);
  }

  // Replace original particles
  particles = std::move(resampled_particles);
}

int SystematicResampling::countDuplicates(const std::vector<size_t>& indices) const
{
  if (indices.empty())
  {
    return 0;
  }

  std::vector<size_t> sorted_indices = indices;
  std::sort(sorted_indices.begin(), sorted_indices.end());

  // Count unique elements
  auto unique_end = std::unique(sorted_indices.begin(), sorted_indices.end());
  return static_cast<int>(std::distance(sorted_indices.begin(), unique_end));
}

}  // namespace vineslam_core
