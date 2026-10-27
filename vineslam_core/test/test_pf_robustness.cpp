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

// ---------------------------------------------------------------------------
// G1. Deterministic shift of the particle set (ground observation)
// ---------------------------------------------------------------------------

TEST(ShiftParticles, MovesPosesAndTransforms)
{
  ParticleFilter pf = makeFilter(ResamplingType::LOW_VARIANCE);
  const std::vector<Particle> before = pf.getParticlesRef();
  pf.shiftParticles(Pose(0.0f, 0.0f, -0.15f, 0.01f, -0.02f, 0.0f));
  const auto& after = pf.getParticlesRef();
  ASSERT_EQ(after.size(), before.size());
  for (size_t i = 0; i < after.size(); ++i)
  {
    EXPECT_FLOAT_EQ(after[i].pose_.x_, before[i].pose_.x_);
    EXPECT_NEAR(after[i].pose_.z_, before[i].pose_.z_ - 0.15f, 1e-6f);
    EXPECT_NEAR(after[i].pose_.R_, before[i].pose_.R_ + 0.01f, 1e-6f);
    EXPECT_NEAR(after[i].pose_.P_, before[i].pose_.P_ - 0.02f, 1e-6f);
    EXPECT_FLOAT_EQ(after[i].weight_, before[i].weight_);
    const Tf expected = after[i].pose_.toTf();
    for (int k = 0; k < 9; ++k)
    {
      EXPECT_FLOAT_EQ(after[i].transform_.R_array_[k], expected.R_array_[k]);
    }
    EXPECT_FLOAT_EQ(after[i].transform_.t_array_[2], expected.t_array_[2]);
  }
}

TEST(ShiftParticles, RigidCorrectionPreservesTheSpread)
{
  ParticleFilter pf = makeFilter(ResamplingType::LOW_VARIANCE);
  const std::vector<Particle> before = pf.getParticlesRef();
  const Pose pivot(0.0f, 0.0f, 0.0f);
  pf.applyRigidCorrection(pivot, 1.0f, 2.0f, 0.1f, static_cast<float>(M_PI) / 2.0f);
  const auto& after = pf.getParticlesRef();
  for (size_t i = 0; i < after.size(); ++i)
  {
    // (x, y) -> (-y, x) + (1, 2)
    EXPECT_NEAR(after[i].pose_.x_, -before[i].pose_.y_ + 1.0f, 1e-5f);
    EXPECT_NEAR(after[i].pose_.y_, before[i].pose_.x_ + 2.0f, 1e-5f);
    EXPECT_NEAR(after[i].pose_.z_, before[i].pose_.z_ + 0.1f, 1e-6f);
    EXPECT_NEAR(std::remainder(after[i].pose_.Y_ - before[i].pose_.Y_ - static_cast<float>(M_PI) / 2.0f, 2.0f * static_cast<float>(M_PI)), 0.0f, 1e-5f);
    EXPECT_FLOAT_EQ(after[i].pose_.R_, before[i].pose_.R_);
    EXPECT_FLOAT_EQ(after[i].transform_.t_array_[0], after[i].pose_.x_);
  }
  // Pairwise distances unchanged
  const float d0 = std::hypot(before[0].pose_.x_ - before[1].pose_.x_, before[0].pose_.y_ - before[1].pose_.y_);
  const float d1 = std::hypot(after[0].pose_.x_ - after[1].pose_.x_, after[0].pose_.y_ - after[1].pose_.y_);
  EXPECT_NEAR(d0, d1, 1e-5f);
}

TEST(ShiftParticles, CorrectionMovesFromToTo)
{
  ParticleFilter pf = makeFilter(ResamplingType::LOW_VARIANCE);
  const std::vector<Particle> before = pf.getParticlesRef();
  const Pose from = before[0].pose_;
  const Pose to(from.x_ + 0.3f, from.y_ - 0.2f, from.z_ + 0.05f, from.R_ + 0.01f, from.P_ - 0.02f, from.Y_ + 0.05f);
  pf.applyCorrection(from, to);
  const auto& after = pf.getParticlesRef();
  // The particle at `from` ends at `to`
  EXPECT_NEAR(after[0].pose_.x_, to.x_, 1e-5f);
  EXPECT_NEAR(after[0].pose_.y_, to.y_, 1e-5f);
  EXPECT_NEAR(after[0].pose_.z_, to.z_, 1e-5f);
  EXPECT_NEAR(after[0].pose_.R_, to.R_, 1e-5f);
  EXPECT_NEAR(after[0].pose_.P_, to.P_, 1e-5f);
  EXPECT_NEAR(after[0].pose_.Y_, to.Y_, 1e-5f);
  // Relative poses (distances) unchanged
  for (size_t i = 1; i < after.size(); ++i)
  {
    const float d0 = std::sqrt(std::pow(before[i].pose_.x_ - before[0].pose_.x_, 2.0f) + std::pow(before[i].pose_.y_ - before[0].pose_.y_, 2.0f) + std::pow(before[i].pose_.z_ - before[0].pose_.z_, 2.0f));
    const float d1 = std::sqrt(std::pow(after[i].pose_.x_ - after[0].pose_.x_, 2.0f) + std::pow(after[i].pose_.y_ - after[0].pose_.y_, 2.0f) + std::pow(after[i].pose_.z_ - after[0].pose_.z_, 2.0f));
    EXPECT_NEAR(d0, d1, 1e-4f);
    EXPECT_FLOAT_EQ(after[i].transform_.t_array_[0], after[i].pose_.x_);
  }
}

// ---------------------------------------------------------------------------
// Fase 1 cleanup: transform orthonormality, random seed
// ---------------------------------------------------------------------------

TEST(Cleanup, TransformStaysOrthonormalOverManyIncrements)
{
  // Plain 2D model (composes transforms): 10000 noiseless increments of 1 cm and 0.01 rad
  OdometryMotionModel2DConfig config;
  config.sigma_xx_ = config.sigma_yy_ = config.sigma_yaw_trans_ = config.sigma_yaw_yaw_ = 0.0f;
  config.sigma_zz_ = config.sigma_roll_ = config.sigma_pitch_ = 0.0f;
  OdometryMotionModel2D model(config);
  std::vector<Particle> particles{ Particle(0, Pose(), 1.0f) };
  double x = 0.0, y = 0.0, yaw = 0.0;
  for (int k = 0; k < 10000; ++k)
  {
    model.applyMotionModel(Pose(0.01f, 0.0f, 0.0f, 0.0f, 0.0f, 0.01f), particles);
    x += 0.01 * std::cos(yaw);
    y += 0.01 * std::sin(yaw);
    yaw += 0.01;
  }
  const auto& R = particles[0].transform_.R_array_;
  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      const float dot = R[i] * R[j] + R[3 + i] * R[3 + j] + R[6 + i] * R[6 + j];
      EXPECT_NEAR(dot, i == j ? 1.0f : 0.0f, 1e-6f) << "columns " << i << ", " << j;
    }
  }
  EXPECT_NEAR(particles[0].pose_.x_, x, 0.01);
  EXPECT_NEAR(particles[0].pose_.y_, y, 0.01);
  EXPECT_NEAR(std::remainder(particles[0].pose_.Y_ - yaw, 2.0 * M_PI), 0.0, 1e-3);
}

std::vector<float> initialXs(unsigned int seed)
{
  ParticleFilterConfig config;
  config.num_particles_ = 20;
  config.random_seed_ = seed;
  ParticleFilter pf(config);
  pf.initialize(Pose(), nullptr);
  std::vector<float> xs;
  for (const auto& p : pf.getParticlesRef())
  {
    xs.push_back(p.pose_.x_);
  }
  return xs;
}

TEST(Cleanup, RandomSeedZeroMeansRandom)
{
  EXPECT_NE(initialXs(0), initialXs(0));
  EXPECT_EQ(initialXs(5), initialXs(5));
}

}  // namespace
}  // namespace vineslam_core
