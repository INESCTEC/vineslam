#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/measurement_models/measurement_model_base.h>
#include <vineslam_core/algorithms/localization/motion_models/odometry_motion_model_2d.h>
#include <vineslam_core/algorithms/localization/particle_filter.h>

#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace vineslam_core
{
namespace
{

// ---------------------------------------------------------------------------
// A. Yaw noise floor proportional to distance (motion_model.sigma_yaw_per_m)
// ---------------------------------------------------------------------------

float yawStd(const std::vector<Particle>& particles)
{
  double mean = 0.0, sq = 0.0;
  for (const auto& p : particles)
  {
    mean += p.pose_.Y_;
  }
  mean /= particles.size();
  for (const auto& p : particles)
  {
    sq += (p.pose_.Y_ - mean) * (p.pose_.Y_ - mean);
  }
  return static_cast<float>(std::sqrt(sq / particles.size()));
}

float yawStdAfterStraightDrive(float sigma_yaw_per_m)
{
  OdometryMotionModel2DConfig config;
  config.sigma_xx_ = config.sigma_yy_ = config.sigma_yaw_trans_ = 0.0f;
  config.sigma_yaw_yaw_ = 0.02f;  // irrelevant here: no rotation
  config.sigma_attitude_ = config.sigma_z_per_m_ = 0.0f;
  config.sigma_yaw_per_m_ = sigma_yaw_per_m;
  config.random_seed_ = 3;
  OdometryMotionModel2D model(config);
  std::vector<Particle> particles;
  for (int i = 0; i < 4000; ++i)
  {
    particles.emplace_back(i, Pose(), 1.0f);
  }
  // 100 increments of 0.1 m straight ahead: 10 m
  for (int k = 0; k < 100; ++k)
  {
    model.applyMotionModelWithAttitude(Pose(0.1f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f), 0.0f, 0.0f, particles);
  }
  return yawStd(particles);
}

TEST(YawNoiseFloor, StraightDriveKeepsYawUncertainty)
{
  // v2 behaviour: no rotation, no yaw noise at all
  EXPECT_LT(yawStdAfterStraightDrive(0.0f), 1e-7f);
  // Random walk: sigma_yaw_per_m * step * sqrt(steps) = 0.002 * 0.1 * 10 = 0.002 rad
  EXPECT_NEAR(yawStdAfterStraightDrive(0.002f), 0.002f, 0.0002f);
}

TEST(YawNoiseFloor, AddsInQuadratureWithRotationNoise)
{
  OdometryMotionModel2DConfig config;
  config.sigma_xx_ = config.sigma_yy_ = config.sigma_yaw_trans_ = 0.0f;
  config.sigma_attitude_ = config.sigma_z_per_m_ = 0.0f;
  config.sigma_yaw_yaw_ = 0.02f;
  config.sigma_yaw_per_m_ = 0.002f;
  config.random_seed_ = 5;
  OdometryMotionModel2D model(config);
  std::vector<Particle> particles;
  for (int i = 0; i < 4000; ++i)
  {
    particles.emplace_back(i, Pose(), 1.0f);
  }
  // One increment: 0.5 m and 0.2 rad -> sqrt((0.02 * 0.2)^2 + (0.002 * 0.5)^2)
  model.applyMotionModelWithAttitude(Pose(0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.2f), 0.0f, 0.0f, particles);
  const float expected = std::sqrt(0.004f * 0.004f + 0.001f * 0.001f);
  EXPECT_NEAR(yawStd(particles), expected, 0.08f * expected);
}

// ---------------------------------------------------------------------------
// B. Adaptive systematic resampling (resampling.type: systematic)
// ---------------------------------------------------------------------------

// Multiplies each particle's weight by factor(particle index)
class FactorModel : public MeasurementModelBase
{
public:
  explicit FactorModel(std::function<float(size_t)> factor) : factor_(std::move(factor))
  {
  }
  void applyMeasurementModel(std::vector<Particle>& particles) override
  {
    for (size_t i = 0; i < particles.size(); ++i)
    {
      particles[i].weight_ *= factor_(i);
    }
  }
  std::string getName() const override
  {
    return "FactorModel";
  }
  bool hasValidData() const override
  {
    return true;
  }
  size_t getMeasurementCount() const override
  {
    return 1;
  }

private:
  std::function<float(size_t)> factor_;
};

ParticleFilter makeFilter(ResamplingType type)
{
  ParticleFilterConfig config;
  config.num_particles_ = 100;
  config.resampling_type_ = type;
  config.systematic_resampling_config_.eff_sample_size_threshold_ = 0.5f;
  config.random_seed_ = 9;
  ParticleFilter pf(config);
  pf.initialize(Pose(), nullptr);
  return pf;
}

bool update(ParticleFilter& pf, std::function<float(size_t)> factor)
{
  pf.addMeasurementModel(std::make_shared<FactorModel>(std::move(factor)));
  return pf.update(true);
}

TEST(AdaptiveResampling, KeepsAndAccumulatesWeightsWhileTheEssIsHigh)
{
  ParticleFilter pf = makeFilter(ResamplingType::SYSTEMATIC);
  // Mild preference for the first half of the particles: ESS stays above 50 %
  auto mild = [](size_t i) { return i < 50 ? 1.2f : 1.0f; };
  ASSERT_TRUE(update(pf, mild));
  ASSERT_TRUE(update(pf, mild));
  EXPECT_EQ(pf.getStats().resample_count_, 0u);
  const auto& p = pf.getParticlesRef();
  // Not resampled, weights carried over and multiplied: ratio 1.2^2
  EXPECT_NEAR(p[0].weight_ / p[99].weight_, 1.44f, 1e-4f);
  EXPECT_GT(pf.getStats().effective_sample_size_, 50.0f);
}

TEST(AdaptiveResampling, ResamplesWhenTheEssDropsAndResetsWeights)
{
  ParticleFilter pf = makeFilter(ResamplingType::SYSTEMATIC);
  // Only 10 particles keep meaningful weight: ESS ~10 %
  ASSERT_TRUE(update(pf, [](size_t i) { return i < 10 ? 1.0f : 1e-4f; }));
  EXPECT_EQ(pf.getStats().resample_count_, 1u);
  for (const auto& p : pf.getParticlesRef())
  {
    EXPECT_FLOAT_EQ(p.weight_, 0.01f);
  }
}

TEST(AdaptiveResampling, LowVarianceStillResamplesEveryUpdate)
{
  ParticleFilter pf = makeFilter(ResamplingType::LOW_VARIANCE);
  auto mild = [](size_t i) { return i < 50 ? 1.2f : 1.0f; };
  ASSERT_TRUE(update(pf, mild));
  ASSERT_TRUE(update(pf, mild));
  EXPECT_EQ(pf.getStats().resample_count_, 2u);
}

}  // namespace
}  // namespace vineslam_core
