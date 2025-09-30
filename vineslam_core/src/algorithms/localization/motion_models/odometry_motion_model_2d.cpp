#include <vineslam_core/algorithms/localization/motion_models/odometry_motion_model_2d.h>

#include <cmath>
#include <random>

namespace vineslam_core
{

OdometryMotionModel2D::OdometryMotionModel2D(const OdometryMotionModel2DConfig& config) : config_(config), generator_(), normal_dist_(0.0f, 1.0f)
{
  resetRandomGenerator(config_.random_seed_);
}

void OdometryMotionModel2D::applyMotionModel(const Pose& odometry_increment, std::vector<Particle>& particles)
{
  // Pre-compute motion metrics once for all particles
  float translation_dist, rotation_magnitude;
  computeMotionMetrics(odometry_increment, translation_dist, rotation_magnitude);

  // Apply motion model to each particle
  for (auto& particle : particles)
  {
    // Generate noise pose for this particle
    Pose noise_pose = generateNoisePose(translation_dist, rotation_magnitude);

    // Create transformation matrices for clean composition
    std::array<float, 9> odom_rotation, noise_rotation;
    odometry_increment.toRotMatrix(odom_rotation);
    noise_pose.toRotMatrix(noise_rotation);

    Tf odometry_transform(odom_rotation, { odometry_increment.x_, odometry_increment.y_, odometry_increment.z_ });
    Tf noise_transform(noise_rotation, { noise_pose.x_, noise_pose.y_, noise_pose.z_ });

    // Apply combined transformation: T_new = T_current * T_odom * T_noise
    Tf combined_increment = odometry_transform * noise_transform;

    // Update particle with combined transformation
    particle.applyTransformIncrement(combined_increment, true);
  }
}

void OdometryMotionModel2D::applyMotionModel(const Pose& odometry_increment, Particle& particle)
{
  // Compute motion metrics
  float translation_dist, rotation_magnitude;
  computeMotionMetrics(odometry_increment, translation_dist, rotation_magnitude);

  // Generate noise pose
  Pose noise_pose = generateNoisePose(translation_dist, rotation_magnitude);

  // Create transformation matrices
  std::array<float, 9> odom_rotation, noise_rotation;
  odometry_increment.toRotMatrix(odom_rotation);
  noise_pose.toRotMatrix(noise_rotation);

  Tf odometry_transform(odom_rotation, { odometry_increment.x_, odometry_increment.y_, odometry_increment.z_ });
  Tf noise_transform(noise_rotation, { noise_pose.x_, noise_pose.y_, noise_pose.z_ });

  // Apply combined transformation
  Tf combined_increment = odometry_transform * noise_transform;
  particle.applyTransformIncrement(combined_increment, true);
}

void OdometryMotionModel2D::updateConfig(const OdometryMotionModel2DConfig& config)
{
  config_ = config;
  resetRandomGenerator(config_.random_seed_);
}

OdometryMotionModel2DConfig OdometryMotionModel2D::getConfig() const
{
  return config_;
}

void OdometryMotionModel2D::resetRandomGenerator(unsigned int seed)
{
  if (seed == 0)
  {
    std::random_device rd;
    seed = rd();
  }
  generator_.seed(seed);
}

float OdometryMotionModel2D::sampleGaussian(float sigma) const
{
  if (sigma <= 0.0f)
  {
    return 0.0f;
  }
  return normal_dist_(generator_) * sigma;
}

void OdometryMotionModel2D::computeMotionMetrics(const Pose& odometry_increment, float& translation_dist, float& rotation_magnitude) const
{
  // Compute 2D translation distance (ignoring Z for 2D model)
  translation_dist = std::sqrt(odometry_increment.x_ * odometry_increment.x_ + odometry_increment.y_ * odometry_increment.y_);

  // Compute rotation magnitude (primarily yaw for 2D model)
  rotation_magnitude = std::abs(odometry_increment.Y_);
}

Pose OdometryMotionModel2D::generateNoisePose(float translation_dist, float rotation_magnitude) const
{
  Pose noise_pose;

  // ========== Translation Noise ==========
  // X and Y noise proportional to translation distance
  noise_pose.x_ = config_.sigma_xx_ * translation_dist * sampleGaussian(1.0f);
  noise_pose.y_ = config_.sigma_yy_ * translation_dist * sampleGaussian(1.0f);

  // Additional Y noise from rotation (vehicle drift during turns)
  noise_pose.x_ += config_.sigma_xy_ * rotation_magnitude * sampleGaussian(1.0f);
  noise_pose.y_ += config_.sigma_xy_ * rotation_magnitude * sampleGaussian(1.0f);

  // Z noise (small, for uneven terrain)
  noise_pose.z_ = config_.sigma_zz_ * translation_dist * sampleGaussian(1.0f);

  // ========== Rotation Noise ==========
  // Primary yaw noise
  noise_pose.Y_ = config_.sigma_yaw_yaw_ * rotation_magnitude * sampleGaussian(1.0f);

  // Additional yaw drift from translation
  noise_pose.Y_ += config_.sigma_yaw_trans_ * translation_dist * sampleGaussian(1.0f);

  // Small roll/pitch noise from motion
  noise_pose.R_ = config_.sigma_roll_ * translation_dist * sampleGaussian(1.0f);
  noise_pose.P_ = config_.sigma_pitch_ * translation_dist * sampleGaussian(1.0f);

  return noise_pose;
}

}  // namespace vineslam_core
