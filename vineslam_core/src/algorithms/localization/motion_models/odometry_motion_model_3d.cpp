#include <vineslam_core/algorithms/localization/motion_models/odometry_motion_model_3d.h>

#include <cmath>
#include <random>

namespace vineslam_core
{

OdometryMotionModel3D::OdometryMotionModel3D(const OdometryMotionModel3DConfig& config) : config_(config), generator_(), normal_dist_(0.0f, 1.0f)
{
  resetRandomGenerator(config_.random_seed_);
}

void OdometryMotionModel3D::applyMotionModel(const Pose& odometry_increment, std::vector<Particle>& particles)
{
  // Apply motion model to each particle
  for (auto& particle : particles)
  {
    applyMotionModel(odometry_increment, particle);
  }
}

void OdometryMotionModel3D::applyMotionModel(const Pose& odometry_increment, Particle& particle)
{
  // Generate noise pose based on full 3DOF motion
  Pose noise_pose = generateNoisePose(odometry_increment);

  // Create transformation matrices for clean composition
  std::array<float, 9> odom_rotation, noise_rotation;
  odometry_increment.toRotMatrix(odom_rotation);
  noise_pose.toRotMatrix(noise_rotation);

  Tf odometry_transform(odom_rotation, { odometry_increment.x_, odometry_increment.y_, odometry_increment.z_ });
  Tf noise_transform(noise_rotation, { noise_pose.x_, noise_pose.y_, noise_pose.z_ });

  // Apply combined transformation: T_new = T_current * T_odom * T_noise
  Tf combined_increment = odometry_transform * noise_transform;

  // Update particle
  particle.applyTransformIncrement(combined_increment, true);
}

void OdometryMotionModel3D::updateConfig(const OdometryMotionModel3DConfig& config)
{
  config_ = config;
  resetRandomGenerator(config_.random_seed_);
}

OdometryMotionModel3DConfig OdometryMotionModel3D::getConfig() const
{
  return config_;
}

void OdometryMotionModel3D::resetRandomGenerator(unsigned int seed)
{
  if (seed == 0)
  {
    std::random_device rd;
    seed = rd();
  }
  generator_.seed(seed);
}

float OdometryMotionModel3D::sampleGaussian(float sigma) const
{
  if (sigma <= 0.0f)
  {
    return 0.0f;
  }
  return normal_dist_(generator_) * sigma;
}

Pose OdometryMotionModel3D::generateNoisePose(const Pose& odometry_increment) const
{
  Pose noise_pose;

  // Pre-compute motion magnitudes for coupling terms
  float translation_dist = calculateTranslationDistance(odometry_increment);
  float rotation_mag = calculateRotationMagnitude(odometry_increment);

  // ========== Translation Noise ==========
  // Primary translation noise (proportional to own motion)
  noise_pose.x_ = config_.sigma_xx_ * std::abs(odometry_increment.x_) * sampleGaussian(1.0f);
  noise_pose.y_ = config_.sigma_yy_ * std::abs(odometry_increment.y_) * sampleGaussian(1.0f);
  noise_pose.z_ = config_.sigma_zz_ * std::abs(odometry_increment.z_) * sampleGaussian(1.0f);

  // Cross-coupling translation noise
  noise_pose.x_ += config_.sigma_xy_ * std::abs(odometry_increment.y_) * sampleGaussian(1.0f);
  noise_pose.x_ += config_.sigma_xz_ * std::abs(odometry_increment.z_) * sampleGaussian(1.0f);
  noise_pose.y_ += config_.sigma_yz_ * std::abs(odometry_increment.z_) * sampleGaussian(1.0f);

  // Translation noise from rotation
  noise_pose.x_ += config_.sigma_trans_rot_ * rotation_mag * sampleGaussian(1.0f);
  noise_pose.y_ += config_.sigma_trans_rot_ * rotation_mag * sampleGaussian(1.0f);
  noise_pose.z_ += config_.sigma_trans_rot_ * rotation_mag * sampleGaussian(1.0f);

  // ========== Rotation Noise ==========
  // Primary rotation noise (proportional to own rotation)
  noise_pose.R_ = config_.sigma_roll_roll_ * std::abs(odometry_increment.R_) * sampleGaussian(1.0f);
  noise_pose.P_ = config_.sigma_pitch_pitch_ * std::abs(odometry_increment.P_) * sampleGaussian(1.0f);
  noise_pose.Y_ = config_.sigma_yaw_yaw_ * std::abs(odometry_increment.Y_) * sampleGaussian(1.0f);

  // Cross-coupling rotation noise
  noise_pose.R_ += config_.sigma_roll_pitch_ * std::abs(odometry_increment.P_) * sampleGaussian(1.0f);
  noise_pose.R_ += config_.sigma_roll_yaw_ * std::abs(odometry_increment.Y_) * sampleGaussian(1.0f);
  noise_pose.P_ += config_.sigma_pitch_yaw_ * std::abs(odometry_increment.Y_) * sampleGaussian(1.0f);

  // Rotation noise from translation
  noise_pose.R_ += config_.sigma_rot_trans_ * translation_dist * sampleGaussian(1.0f);
  noise_pose.P_ += config_.sigma_rot_trans_ * translation_dist * sampleGaussian(1.0f);
  noise_pose.Y_ += config_.sigma_rot_trans_ * translation_dist * sampleGaussian(1.0f);

  return noise_pose;
}

float OdometryMotionModel3D::calculateTranslationDistance(const Pose& odometry_increment) const
{
  return std::sqrt(odometry_increment.x_ * odometry_increment.x_ + odometry_increment.y_ * odometry_increment.y_ + odometry_increment.z_ * odometry_increment.z_);
}

float OdometryMotionModel3D::calculateRotationMagnitude(const Pose& odometry_increment) const
{
  // Combined rotation magnitude using Euclidean norm
  return std::sqrt(odometry_increment.R_ * odometry_increment.R_ + odometry_increment.P_ * odometry_increment.P_ + odometry_increment.Y_ * odometry_increment.Y_);
}

}  // namespace vineslam_core
