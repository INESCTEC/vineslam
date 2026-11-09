#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/resampling/low_variance_resampling.h>

#include <vector>

namespace vineslam_core
{
namespace
{

constexpr size_t kNumParticles = 1000;

// Particles placed at x = index, so each particle's ancestor can be recovered from its pose
std::vector<Particle> makeParticles(const std::vector<float>& weights)
{
  std::vector<Particle> particles;
  for (size_t i = 0; i < weights.size(); ++i)
  {
    particles.emplace_back(static_cast<int>(i), Pose(static_cast<float>(i), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f), weights[i]);
  }
  return particles;
}

size_t countAncestor(const std::vector<Particle>& particles, float x)
{
  size_t count = 0;
  for (const auto& p : particles)
  {
    count += (p.pose_.x_ == x) ? 1 : 0;
  }
  return count;
}

TEST(LowVarianceResampling, WeightsAreUniformAfterResampling)
{
  std::vector<float> weights(kNumParticles, 0.1f / (kNumParticles - 1));
  weights[0] = 0.9f;
  auto particles = makeParticles(weights);

  LowVarianceResampling resampler;
  resampler.setSeed(42);
  resampler.resample(particles);

  ASSERT_EQ(particles.size(), kNumParticles);
  float sum = 0.0f;
  for (const auto& p : particles)
  {
    EXPECT_FLOAT_EQ(p.weight_, 1.0f / kNumParticles);
    sum += p.weight_;
  }
  EXPECT_NEAR(sum, 1.0f, 1e-4f);
}

TEST(LowVarianceResampling, SamplesProportionallyToWeights)
{
  std::vector<float> weights(kNumParticles, 0.1f / (kNumParticles - 1));
  weights[0] = 0.9f;
  auto particles = makeParticles(weights);

  LowVarianceResampling resampler;
  resampler.setSeed(42);
  resampler.resample(particles);

  // Low variance resampling is deterministic up to one interval: 900 +- 1 copies
  EXPECT_NEAR(static_cast<double>(countAncestor(particles, 0.0f)), 900.0, 1.0);
}

TEST(LowVarianceResampling, UniformLikelihoodDoesNotChangeDistribution)
{
  // Regression: weights must not carry over between filter updates. After a first
  // resampling, an update with a uniform likelihood followed by a second resampling must
  // leave the ancestor proportions unchanged.
  std::vector<float> weights(kNumParticles, 0.5f / (kNumParticles - 1));
  weights[0] = 0.5f;
  auto particles = makeParticles(weights);

  LowVarianceResampling resampler;
  resampler.setSeed(7);
  resampler.resample(particles);
  const size_t after_first = countAncestor(particles, 0.0f);

  // Uniform likelihood + normalization, as ParticleFilter::update() does
  float sum = 0.0f;
  for (auto& p : particles)
  {
    p.weight_ *= 1.0f;
    sum += p.weight_;
  }
  for (auto& p : particles)
  {
    p.weight_ /= sum;
  }

  resampler.resample(particles);
  EXPECT_NEAR(static_cast<double>(countAncestor(particles, 0.0f)), static_cast<double>(after_first), 1.0);
}

}  // namespace
}  // namespace vineslam_core
