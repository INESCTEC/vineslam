#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/motion_models/odometry_motion_model_2d.h>
#include <vineslam_core/algorithms/localization/particle_filter.h>

#include <cmath>
#include <vector>

namespace vineslam_core
{
namespace
{

OdometryMotionModel2DConfig noiseFreeConfig()
{
  OdometryMotionModel2DConfig config;
  config.sigma_xx_ = 0.0f;
  config.sigma_yy_ = 0.0f;
  config.sigma_yaw_yaw_ = 0.0f;
  config.sigma_yaw_trans_ = 0.0f;
  config.sigma_zz_ = 0.0f;
  config.sigma_roll_ = 0.0f;
  config.sigma_pitch_ = 0.0f;
  config.sigma_attitude_ = 0.0f;
  config.sigma_z_per_m_ = 0.0f;
  config.random_seed_ = 1;
  return config;
}

std::vector<Particle> makeParticles(size_t n, const Pose& pose)
{
  std::vector<Particle> particles;
  for (size_t i = 0; i < n; ++i)
  {
    particles.emplace_back(static_cast<int>(i), pose, 1.0f / n);
  }
  return particles;
}

TEST(MotionModelAttitude, RollPitchAreSetByImuNotAccumulated)
{
  OdometryMotionModel2D model(noiseFreeConfig());
  auto particles = makeParticles(10, Pose(0, 0, 0, 0.3f, -0.3f, 0));  // wrong initial attitude
  for (int i = 0; i < 100; ++i)
  {
    model.applyMotionModelWithAttitude(Pose(0.05f, 0, 0, 0, 0, 0.01f), 0.02f, -0.04f, particles);
  }
  for (const auto& p : particles)
  {
    EXPECT_NEAR(p.pose_.R_, 0.02f, 1e-5f);
    EXPECT_NEAR(p.pose_.P_, -0.04f, 1e-5f);
  }
}

TEST(MotionModelAttitude, AttitudeNoiseDoesNotRandomWalk)
{
  OdometryMotionModel2DConfig config = noiseFreeConfig();
  config.sigma_attitude_ = 0.01f;
  OdometryMotionModel2D model(config);
  auto particles = makeParticles(2000, Pose());
  for (int i = 0; i < 500; ++i)
  {
    model.applyMotionModelWithAttitude(Pose(0.05f, 0, 0, 0, 0, 0), 0.0f, 0.0f, particles);
  }
  double sum = 0.0, sum2 = 0.0;
  for (const auto& p : particles)
  {
    sum += p.pose_.P_;
    sum2 += p.pose_.P_ * p.pose_.P_;
  }
  const double mean = sum / particles.size();
  const double std = std::sqrt(sum2 / particles.size() - mean * mean);
  EXPECT_NEAR(mean, 0.0, 0.002);
  EXPECT_NEAR(std, 0.01, 0.002);  // stays at sigma_attitude_ after 500 steps
}

TEST(MotionModelAttitude, ZFollowsSlope)
{
  // Driving 1 m forward nose-up (negative pitch in REP-103) on a 0.1 rad slope
  OdometryMotionModel2D model(noiseFreeConfig());
  auto particles = makeParticles(1, Pose());
  for (int i = 0; i < 20; ++i)
  {
    model.applyMotionModelWithAttitude(Pose(0.05f, 0, 0, 0, 0, 0), 0.0f, -0.1f, particles);
  }
  EXPECT_NEAR(particles[0].pose_.x_, std::cos(0.1f), 1e-4f);
  EXPECT_NEAR(particles[0].pose_.z_, std::sin(0.1f), 1e-4f);
}

TEST(MotionModelAttitude, SlopeIsAlongHeading)
{
  // Heading +90 deg, nose-up: climbs while moving along +y, x unchanged
  OdometryMotionModel2D model(noiseFreeConfig());
  auto particles = makeParticles(1, Pose(0, 0, 0, 0, 0, static_cast<float>(M_PI / 2)));
  model.applyMotionModelWithAttitude(Pose(1.0f, 0, 0, 0, 0, 0), 0.0f, -0.1f, particles);
  EXPECT_NEAR(particles[0].pose_.x_, 0.0f, 1e-4f);
  EXPECT_NEAR(particles[0].pose_.y_, std::cos(0.1f), 1e-4f);
  EXPECT_NEAR(particles[0].pose_.z_, std::sin(0.1f), 1e-4f);
}

TEST(MotionModelAttitude, NoZNoiseWhenNotMoving)
{
  OdometryMotionModel2DConfig config = noiseFreeConfig();
  config.sigma_z_per_m_ = 0.5f;
  OdometryMotionModel2D model(config);
  auto particles = makeParticles(100, Pose());
  for (int i = 0; i < 100; ++i)
  {
    model.applyMotionModelWithAttitude(Pose(0, 0, 0, 0, 0, 0.01f), 0.0f, 0.0f, particles);
  }
  for (const auto& p : particles)
  {
    EXPECT_FLOAT_EQ(p.pose_.z_, 0.0f);
  }
}

TEST(MotionModelAttitude, TransformMatchesPose)
{
  OdometryMotionModel2D model(noiseFreeConfig());
  auto particles = makeParticles(1, Pose());
  model.applyMotionModelWithAttitude(Pose(0.5f, 0.1f, 0, 0, 0, 0.2f), 0.05f, -0.07f, particles);
  const Tf expected = particles[0].pose_.toTf();
  for (int i = 0; i < 9; ++i)
  {
    EXPECT_FLOAT_EQ(particles[0].transform_.R_array_[i], expected.R_array_[i]);
  }
  for (int i = 0; i < 3; ++i)
  {
    EXPECT_FLOAT_EQ(particles[0].transform_.t_array_[i], expected.t_array_[i]);
  }
}

TEST(MotionModelAttitude, ParticleFilterUsesAttitudeOnlyInAttitudeMode)
{
  ParticleFilterConfig config;
  config.num_particles_ = 10;
  config.motion_2d_config_ = noiseFreeConfig();
  config.initial_uncertainty_ = Pose(0, 0, 0, 0, 0, 0);

  config.motion_model_type_ = MotionModelType::ODOMETRY_2D_IMU_ATTITUDE;
  ParticleFilter attitude_pf(config);
  attitude_pf.initialize(Pose());
  attitude_pf.predict(Pose(0.1f, 0, 0, 0, 0, 0), 0.0f, -0.1f);
  EXPECT_NEAR(attitude_pf.getEstimatedPose().P_, -0.1f, 1e-5f);

  config.motion_model_type_ = MotionModelType::ODOMETRY_2D;
  ParticleFilter plain_pf(config);
  plain_pf.initialize(Pose());
  plain_pf.predict(Pose(0.1f, 0, 0, 0, 0, 0), 0.0f, -0.1f);
  EXPECT_NEAR(plain_pf.getEstimatedPose().P_, 0.0f, 1e-3f);
}

}  // namespace
}  // namespace vineslam_core
