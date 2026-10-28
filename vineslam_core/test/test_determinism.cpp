#include <gtest/gtest.h>

#include <vineslam_core/algorithms/filters/ransac.h>
#include <vineslam_core/algorithms/localization/measurement_models/measurement_model_base.h>
#include <vineslam_core/algorithms/localization/particle_filter.h>

#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

namespace vineslam_core
{
namespace
{

// Weights the particles by their distance to a fixed pose, so that resampling has work to do
class TargetModel : public MeasurementModelBase
{
public:
  explicit TargetModel(const Pose& target) : target_(target)
  {
  }
  void applyMeasurementModel(std::vector<Particle>& particles) override
  {
    for (auto& p : particles)
    {
      const float dx = p.pose_.x_ - target_.x_, dy = p.pose_.y_ - target_.y_, dyaw = p.pose_.Y_ - target_.Y_;
      p.weight_ *= std::exp(-(dx * dx + dy * dy) / 0.02f - dyaw * dyaw / 0.002f);
    }
  }
  std::string getName() const override
  {
    return "TargetModel";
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
  Pose target_;
};

// Initialisation, prediction with noise and resampling, as the node: every random generator of the filter is used
std::vector<Particle> runFilter(unsigned int seed, MotionModelType motion, ResamplingType resampling)
{
  ParticleFilterConfig config;
  config.num_particles_ = 200;
  config.motion_model_type_ = motion;
  config.resampling_type_ = resampling;
  config.systematic_resampling_config_.eff_sample_size_threshold_ = 0.9f;
  // Same derivation as the localization node's random_seed parameter
  config.random_seed_ = seed;
  config.motion_2d_config_.random_seed_ = seed + 1;
  config.motion_3d_config_.random_seed_ = seed + 2;
  config.systematic_resampling_config_.random_seed_ = seed + 3;
  ParticleFilter pf(config);
  pf.initialize(Pose(), nullptr);
  Pose target;
  for (int k = 0; k < 30; ++k)
  {
    const Pose increment(0.1f, 0.0f, 0.0f, 0.0f, 0.0f, 0.01f);
    target = Pose(target.x_ + 0.1f * std::cos(target.Y_), target.y_ + 0.1f * std::sin(target.Y_), 0.0f, 0.0f, 0.0f, target.Y_ + 0.01f);
    if (motion == MotionModelType::ODOMETRY_2D_IMU_ATTITUDE)
    {
      pf.predict(increment, 0.01f, -0.02f);
    }
    else
    {
      pf.predict(increment);
    }
    pf.clearMeasurementModels();
    pf.addMeasurementModel(std::make_shared<TargetModel>(target));
    pf.update(true);
  }
  return pf.getParticles();
}

void expectIdentical(const std::vector<Particle>& a, const std::vector<Particle>& b)
{
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i)
  {
    // Bitwise: the same seed must give the same floating point operations
    EXPECT_EQ(a[i].pose_.x_, b[i].pose_.x_) << "particle " << i;
    EXPECT_EQ(a[i].pose_.y_, b[i].pose_.y_) << "particle " << i;
    EXPECT_EQ(a[i].pose_.z_, b[i].pose_.z_) << "particle " << i;
    EXPECT_EQ(a[i].pose_.R_, b[i].pose_.R_) << "particle " << i;
    EXPECT_EQ(a[i].pose_.P_, b[i].pose_.P_) << "particle " << i;
    EXPECT_EQ(a[i].pose_.Y_, b[i].pose_.Y_) << "particle " << i;
    EXPECT_EQ(a[i].weight_, b[i].weight_) << "particle " << i;
  }
}

bool anyDifferent(const std::vector<Particle>& a, const std::vector<Particle>& b)
{
  for (size_t i = 0; i < a.size() && i < b.size(); ++i)
  {
    if (a[i].pose_.x_ != b[i].pose_.x_ || a[i].pose_.Y_ != b[i].pose_.Y_)
    {
      return true;
    }
  }
  return a.size() != b.size();
}

struct Combination
{
  MotionModelType motion_;
  ResamplingType resampling_;
};

const Combination kCombinations[] = {
  { MotionModelType::ODOMETRY_2D, ResamplingType::LOW_VARIANCE },
  { MotionModelType::ODOMETRY_2D, ResamplingType::SYSTEMATIC },
  { MotionModelType::ODOMETRY_2D_IMU_ATTITUDE, ResamplingType::SYSTEMATIC },
  { MotionModelType::ODOMETRY_3D, ResamplingType::LOW_VARIANCE },
};

TEST(Determinism, SameSeedSameParticles)
{
  for (const auto& c : kCombinations)
  {
    SCOPED_TRACE("motion " + std::to_string(static_cast<int>(c.motion_)) + ", resampling " + std::to_string(static_cast<int>(c.resampling_)));
    expectIdentical(runFilter(7, c.motion_, c.resampling_), runFilter(7, c.motion_, c.resampling_));
  }
}

TEST(Determinism, DifferentSeedDifferentParticles)
{
  // Guards against a generator silently ignoring its seed (the test above would then still pass)
  for (const auto& c : kCombinations)
  {
    SCOPED_TRACE("motion " + std::to_string(static_cast<int>(c.motion_)) + ", resampling " + std::to_string(static_cast<int>(c.resampling_)));
    EXPECT_TRUE(anyDifferent(runFilter(7, c.motion_, c.resampling_), runFilter(8, c.motion_, c.resampling_)));
  }
}

Plane ransacPlane(unsigned int seed)
{
  // Ground plane z = 0.02 x with some noise, and 30 % outliers above it
  std::vector<Point> points;
  unsigned int lcg = 12345;
  auto next = [&lcg]() {
    lcg = lcg * 1103515245u + 12345u;
    return static_cast<float>((lcg >> 8) & 0xFFFF) / 65535.0f;
  };
  for (int i = 0; i < 300; ++i)
  {
    const float x = 4.0f * next() - 2.0f, y = 4.0f * next() - 2.0f;
    const float z = i % 10 < 3 ? 0.3f + next() : 0.02f * x + 0.01f * (next() - 0.5f);
    points.emplace_back(x, y, z, 0.0f);
  }
  std::srand(seed);
  Plane plane;
  EXPECT_TRUE(Ransac::process(points, plane, 20, 0.05f));
  return plane;
}

TEST(Determinism, RansacSameSeedSamePlane)
{
  const Plane a = ransacPlane(11), b = ransacPlane(11);
  EXPECT_EQ(a.a_, b.a_);
  EXPECT_EQ(a.b_, b.b_);
  EXPECT_EQ(a.c_, b.c_);
  EXPECT_EQ(a.d_, b.d_);
  EXPECT_EQ(a.points_.size(), b.points_.size());
}

}  // namespace
}  // namespace vineslam_core
