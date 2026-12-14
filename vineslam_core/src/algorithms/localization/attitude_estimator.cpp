#include <vineslam_core/algorithms/localization/attitude_estimator.h>

#include <algorithm>
#include <cmath>

namespace vineslam_core
{

AttitudeEstimator::AttitudeEstimator(const AttitudeEstimatorConfig& config) : config_(config)
{
}

void AttitudeEstimator::update(double timestamp, const Eigen::Vector3d& raw_gyro, const Eigen::Vector3d& accel, const Eigen::Vector3d& kinematic_accel, bool stationary)
{
  const Eigen::Vector3d gravity = accel - kinematic_accel;
  const double dt = timestamp - last_timestamp_;

  // A sample not after the previous one (repeated or out-of-order stamp) is ignored: the next
  // sample spans the whole interval, so no rotation is lost. Re-initialising from its
  // accelerometer instead would set the attitude to one raw, vibrating sample.
  if (initialized_ && dt <= 0.0)
  {
    return;
  }

  // Gyro bias: a stationary robot must read zero rate. Running mean over the first samples,
  // then exponential forgetting to follow slow (thermal) bias changes
  if (config_.estimate_gyro_bias_ && stationary && raw_gyro.norm() < config_.max_rate_for_gyro_bias_)
  {
    ++gyro_bias_samples_;
    double alpha = 1.0 / static_cast<double>(gyro_bias_samples_);
    if (initialized_ && dt > 0.0 && dt <= config_.max_dt_)
    {
      alpha = std::max(alpha, std::min(1.0, dt / config_.gyro_bias_time_constant_));
    }
    gyro_bias_ += alpha * (raw_gyro - gyro_bias_);
  }
  const Eigen::Vector3d gyro = config_.estimate_gyro_bias_ ? Eigen::Vector3d(raw_gyro - gyro_bias_) : raw_gyro;

  if (!initialized_ || dt > config_.max_dt_)
  {
    initialize(timestamp, gravity);
    return;
  }
  last_timestamp_ = timestamp;

  // Propagation: "up" is fixed in the world, so in the body frame it rotates by -gyro*dt
  const double angle = gyro.norm() * dt;
  if (angle > 1e-12)
  {
    up_ = Eigen::AngleAxisd(-angle, gyro.normalized()) * up_;
  }

  // Learn the reference gravity norm while not rotating (absorbs accelerometer scale errors)
  const double norm = gravity.norm();
  if (gyro.norm() < config_.max_rate_for_gravity_norm_)
  {
    const double alpha = std::min(1.0, dt / config_.gravity_norm_time_constant_);
    gravity_norm_ += alpha * (norm - gravity_norm_);
  }

  // Correction towards the measured gravity direction, only without significant linear acceleration
  last_corrected_ = norm > 0.0 && std::abs(norm - gravity_norm_) < config_.max_gravity_norm_deviation_ * gravity_norm_;
  if (last_corrected_)
  {
    const double alpha = std::min(1.0, dt / config_.time_constant_);
    up_ += alpha * (gravity / norm - up_);
  }
  up_.normalize();
}

void AttitudeEstimator::initialize(double timestamp, const Eigen::Vector3d& accel)
{
  const double norm = accel.norm();
  if (norm <= 0.0)
  {
    return;
  }
  up_ = accel / norm;
  if (!initialized_)
  {
    gravity_norm_ = norm;
  }
  last_timestamp_ = timestamp;
  last_corrected_ = true;
  initialized_ = true;
}

bool AttitudeEstimator::isInitialized() const
{
  return initialized_;
}

double AttitudeEstimator::roll() const
{
  return std::atan2(up_.y(), up_.z());
}

double AttitudeEstimator::pitch() const
{
  return -std::atan2(up_.x(), std::hypot(up_.y(), up_.z()));
}

const Eigen::Vector3d& AttitudeEstimator::up() const
{
  return up_;
}

double AttitudeEstimator::gravityNorm() const
{
  return gravity_norm_;
}

bool AttitudeEstimator::lastSampleCorrected() const
{
  return last_corrected_;
}

const Eigen::Vector3d& AttitudeEstimator::gyroBias() const
{
  return gyro_bias_;
}

size_t AttitudeEstimator::gyroBiasSamples() const
{
  return gyro_bias_samples_;
}

void AttitudeEstimator::reset()
{
  initialized_ = false;
  last_corrected_ = false;
  last_timestamp_ = 0.0;
  gravity_norm_ = 0.0;
  up_ = Eigen::Vector3d::UnitZ();
  gyro_bias_ = Eigen::Vector3d::Zero();
  gyro_bias_samples_ = 0;
}

}  // namespace vineslam_core
