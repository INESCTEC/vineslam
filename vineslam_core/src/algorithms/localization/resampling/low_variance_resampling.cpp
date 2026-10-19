#include <vineslam_core/algorithms/localization/resampling/low_variance_resampling.h>

#include <cstdlib>
#include <ctime>

namespace vineslam_core
{

LowVarianceResampling::LowVarianceResampling() : seed_state_(static_cast<unsigned int>(std::time(nullptr)))
{
  // Initialize random seed
  srand48(seed_state_);
}

void LowVarianceResampling::resample(std::vector<Particle>& particles)
{
  if (particles.empty())
  {
    return;
  }

  float cweight = 0.0f;
  uint32_t n = static_cast<uint32_t>(particles.size());

  // - Compute the cumulative weights
  for (const auto& p : particles)
  {
    cweight += p.weight_;
  }

  // - Compute the interval
  float interval = cweight / static_cast<float>(n);

  // - Compute the initial target weight
  float target = interval * generateRandom();

  // - Compute the resampled indexes
  cweight = 0.0f;
  std::vector<uint32_t> indexes(n);
  uint32_t resampled_count = 0;
  uint32_t i = 0;

  for (const auto& p : particles)
  {
    cweight += p.weight_;
    while (cweight > target && resampled_count < n)
    {
      indexes[resampled_count++] = i;
      target += interval;
    }
    i++;
  }

  while (resampled_count < n)
  {
    indexes[resampled_count++] = n - 1;
  }

  // - Update particle set
  // Create temporary copy to avoid overwriting during iteration
  std::vector<Particle> original_particles = particles;

  for (size_t j = 0; j < indexes.size(); j++)
  {
    particles[j] = original_particles[indexes[j]];

    // After resampling the set represents the posterior by particle density, so weights
    // must be reset; keeping the parent weight would compound every past likelihood
    particles[j].weight_ = 1.0f / static_cast<float>(n);

    // Update particle ID to maintain uniqueness
    particles[j].id_ = static_cast<int>(j);
  }
}

void LowVarianceResampling::setSeed(unsigned int seed)
{
  if (seed == 0)
  {
    seed = static_cast<unsigned int>(std::time(nullptr));
  }

  seed_state_ = seed;
  srand48(seed);
}

float LowVarianceResampling::generateRandom() const
{
  return static_cast<float>(drand48());
}

}  // namespace vineslam_core
