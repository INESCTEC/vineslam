#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/attitude_estimator.h>

#include <cmath>

namespace vineslam_core
{
namespace
{

constexpr double kDt = 0.05;  // 20 Hz, as the UM7 in greenhouse dataset
constexpr double kG = 8.66;   // deliberately not 9.81: accelerometer scale error must not matter
constexpr double kTolRad = 0.2 * M_PI / 180.0;

// Specific force read at rest by an IMU with the given roll/pitch (ZYX convention): R^T * (0, 0, g)
Eigen::Vector3d staticAccel(double roll, double pitch)
{
  return kG * Eigen::Vector3d(-std::sin(pitch), std::sin(roll) * std::cos(pitch), std::cos(roll) * std::cos(pitch));
}

TEST(AttitudeEstimator, InitializesFromStaticTilt)
{
  AttitudeEstimator est;
  const double roll = 0.1, pitch = -0.15;
  est.update(0.0, Eigen::Vector3d::Zero(), staticAccel(roll, pitch));
  ASSERT_TRUE(est.isInitialized());
  EXPECT_NEAR(est.roll(), roll, kTolRad);
  EXPECT_NEAR(est.pitch(), pitch, kTolRad);
}

TEST(AttitudeEstimator, PureRotationFollowsGyro)
{
  // Rolling at a constant rate with the accelerometer blocked (norm far from g): gyro only
  AttitudeEstimator est;
  est.update(0.0, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
  const double rate = 0.2;  // rad/s about x
  double t = 0.0;
  for (int i = 0; i < 20; ++i)
  {
    t += kDt;
    est.update(t, Eigen::Vector3d(rate, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 2.0 * kG));
    EXPECT_FALSE(est.lastSampleCorrected());
  }
  EXPECT_NEAR(est.roll(), rate * 20 * kDt, kTolRad);
  EXPECT_NEAR(est.pitch(), 0.0, kTolRad);
}

TEST(AttitudeEstimator, ConvergesToGravityDespiteGyroBias)
{
  // Level and static, gyro with a constant pitch-rate bias: the accelerometer bounds the error
  AttitudeEstimatorConfig config;
  config.time_constant_ = 1.0;
  AttitudeEstimator est(config);
  const double bias = 0.01;  // rad/s
  double t = 0.0;
  est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
  for (int i = 0; i < 2000; ++i)
  {
    t += kDt;
    est.update(t, Eigen::Vector3d(0.0, bias, 0.0), staticAccel(0.0, 0.0));
  }
  // Steady-state error of a first-order complementary filter: bias * time_constant
  EXPECT_LT(std::abs(est.pitch()), 1.5 * bias * config.time_constant_);
  EXPECT_LT(std::abs(est.roll()), kTolRad);
}

TEST(AttitudeEstimator, RejectsLinearAccelerationTransient)
{
  // Level robot braking hard (3 m/s^2 along x): the tilt must not follow the accelerometer
  AttitudeEstimator est;
  double t = 0.0;
  for (int i = 0; i < 100; ++i)
  {
    t += kDt;
    est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
  }
  for (int i = 0; i < 20; ++i)
  {
    t += kDt;
    est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0) + Eigen::Vector3d(-3.0, 0.0, 0.0));
  }
  EXPECT_NEAR(est.pitch(), 0.0, kTolRad);
}

TEST(AttitudeEstimator, RemovesKnownCentripetalAcceleration)
{
  // Level robot turning: v*w = 0.5 m/s^2 lateral, small enough to pass the norm gate
  // (|a| deviation ~0.17 %) but would bias roll by ~3.3 deg if not removed
  AttitudeEstimator est;
  const Eigen::Vector3d centripetal(0.0, 0.5, 0.0);
  double t = 0.0;
  est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0) + centripetal, centripetal);
  for (int i = 0; i < 400; ++i)
  {
    t += kDt;
    est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0) + centripetal, centripetal);
  }
  EXPECT_NEAR(est.roll(), 0.0, kTolRad);
}

TEST(AttitudeEstimator, LearnsGravityNormOnline)
{
  AttitudeEstimator est;
  double t = 0.0;
  est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
  EXPECT_NEAR(est.gravityNorm(), kG, 1e-9);
}

TEST(AttitudeEstimator, ReinitializesAfterLargeGap)
{
  AttitudeEstimator est;
  est.update(0.0, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
  est.update(10.0, Eigen::Vector3d::Zero(), staticAccel(0.2, 0.0));
  EXPECT_NEAR(est.roll(), 0.2, kTolRad);
}

// UM7 on greenhouse dataset: pitch-rate bias in base_link measured at rest
const Eigen::Vector3d kGyroBias(0.0031, 0.0056, 0.0014);

double steadyStatePitchError(bool estimate_bias)
{
  AttitudeEstimatorConfig config;
  config.estimate_gyro_bias_ = estimate_bias;
  AttitudeEstimator est(config);
  double t = 0.0;
  // 45 s stopped (as at the start of the bag), then 60 s "driving" on level ground
  for (int i = 0; i < 900; ++i, t += kDt)
  {
    est.update(t, kGyroBias, staticAccel(0.0, 0.0), Eigen::Vector3d::Zero(), true);
  }
  for (int i = 0; i < 1200; ++i, t += kDt)
  {
    est.update(t, kGyroBias, staticAccel(0.0, 0.0), Eigen::Vector3d::Zero(), false);
  }
  return est.pitch();
}

TEST(AttitudeEstimator, IgnoresRepeatedTimestamps)
{
  // Some IMU drivers repeat the stamp of a sample (CitrusFarm MicroStrain: 17 % of the samples). A
  // repeated-stamp sample carrying a vibration peak of the accelerometer must not reset the attitude
  AttitudeEstimator est;
  double t = 0.0;
  est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
  for (int i = 1; i <= 600; ++i)
  {
    if (i % 6 == 0)
    {
      // same stamp as the previous sample, accelerometer tilted ~20 deg by the vibration
      est.update(t, Eigen::Vector3d::Zero(), Eigen::Vector3d(-3.7, 3.7, 9.0));
    }
    else
    {
      t += 0.005;
      est.update(t, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
    }
    ASSERT_NEAR(est.roll(), 0.0, 1.0 * M_PI / 180.0) << "sample " << i;
    ASSERT_NEAR(est.pitch(), 0.0, 1.0 * M_PI / 180.0) << "sample " << i;
  }
}

TEST(AttitudeEstimator, RepeatedTimestampsLoseNoRotation)
{
  // The sample after a repeated stamp spans the whole interval: no rotation is lost
  AttitudeEstimator est;
  est.update(0.0, Eigen::Vector3d::Zero(), staticAccel(0.0, 0.0));
  const double rate = 0.2;  // rad/s about x, accelerometer blocked (gyro only)
  double t = 0.0;
  for (int i = 0; i < 20; ++i)
  {
    t += kDt;
    est.update(t, Eigen::Vector3d(rate, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 2.0 * kG));
    est.update(t, Eigen::Vector3d(rate, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 2.0 * kG));  // repeated stamp
  }
  EXPECT_NEAR(est.roll(), rate * 20 * kDt, kTolRad);
}

TEST(AttitudeEstimator, GyroBiasCausesSteadyStateTiltError)
{
  // Documents the v3 step 3c issue: bias * time_constant = 0.0056 * 1.5 s = 0.48 deg
  EXPECT_NEAR(steadyStatePitchError(false), 0.0056 * 1.5, 0.1 * 0.0056 * 1.5);
}

TEST(AttitudeEstimator, GyroBiasLearnedWhileStationaryRemovesTiltError)
{
  EXPECT_LT(std::abs(steadyStatePitchError(true)), 0.02 * M_PI / 180.0);
}

TEST(AttitudeEstimator, GyroBiasEstimateMatchesTrueBias)
{
  AttitudeEstimatorConfig config;
  config.estimate_gyro_bias_ = true;
  AttitudeEstimator est(config);
  double t = 0.0;
  for (int i = 0; i < 200; ++i, t += kDt)
  {
    est.update(t, kGyroBias, staticAccel(0.0, 0.0), Eigen::Vector3d::Zero(), true);
  }
  EXPECT_EQ(est.gyroBiasSamples(), 200u);
  EXPECT_LT((est.gyroBias() - kGyroBias).norm(), 1e-9);
}

TEST(AttitudeEstimator, GyroBiasNotLearnedWhileMovingOrDisabled)
{
  AttitudeEstimatorConfig config;
  config.estimate_gyro_bias_ = true;
  AttitudeEstimator moving(config);
  AttitudeEstimator disabled;  // estimate_gyro_bias_ = false by default
  double t = 0.0;
  for (int i = 0; i < 100; ++i, t += kDt)
  {
    moving.update(t, kGyroBias, staticAccel(0.0, 0.0), Eigen::Vector3d::Zero(), false);
    disabled.update(t, kGyroBias, staticAccel(0.0, 0.0), Eigen::Vector3d::Zero(), true);
  }
  EXPECT_EQ(moving.gyroBiasSamples(), 0u);
  EXPECT_EQ(disabled.gyroBiasSamples(), 0u);
  EXPECT_DOUBLE_EQ(disabled.gyroBias().norm(), 0.0);
}

TEST(AttitudeEstimator, GyroBiasIgnoresRotationReportedAsStationary)
{
  // Odometry says "stopped" but the robot is rotating (e.g. lifted, slipping): not a bias sample
  AttitudeEstimatorConfig config;
  config.estimate_gyro_bias_ = true;
  AttitudeEstimator est(config);
  double t = 0.0;
  for (int i = 0; i < 100; ++i, t += kDt)
  {
    est.update(t, Eigen::Vector3d(0.0, 0.0, 0.3), staticAccel(0.0, 0.0), Eigen::Vector3d::Zero(), true);
  }
  EXPECT_EQ(est.gyroBiasSamples(), 0u);
}

}  // namespace
}  // namespace vineslam_core
