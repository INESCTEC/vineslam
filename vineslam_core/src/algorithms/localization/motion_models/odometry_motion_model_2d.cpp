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

void OdometryMotionModel2D::applyMotionModelWithAttitude(const Pose& odometry_increment, float roll, float pitch, std::vector<Particle>& particles)
{
  float translation_dist, rotation_magnitude;
  computeMotionMetrics(odometry_increment, translation_dist, rotation_magnitude);

  for (auto& particle : particles)
  {
    const Pose noise = generateNoisePose(translation_dist, rotation_magnitude);

    // Body-frame translation (+ noise), applied with the new attitude and the current yaw
    Pose new_pose(0.0f, 0.0f, 0.0f, roll + sampleGaussian(config_.sigma_attitude_), pitch + sampleGaussian(config_.sigma_attitude_), particle.pose_.Y_);
    std::array<float, 9> R;
    new_pose.toRotMatrix(R);
    const float dx = odometry_increment.x_ + noise.x_;
    const float dy = odometry_increment.y_ + noise.y_;

    particle.storePreviousState();
    new_pose.x_ = particle.pose_.x_ + R[0] * dx + R[1] * dy;
    new_pose.y_ = particle.pose_.y_ + R[3] * dx + R[4] * dy;
    new_pose.z_ = particle.pose_.z_ + R[6] * dx + R[7] * dy + sampleGaussian(config_.sigma_z_per_m_ * translation_dist);
    new_pose.Y_ = particle.pose_.Y_ + odometry_increment.Y_ + noise.Y_;
    new_pose.normalize();

    particle.pose_ = new_pose;
    particle.updateTransform();
  }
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

  noise_pose.x_ = config_.sigma_xx_ * translation_dist * sampleGaussian(1.0) + config_.sigma_yaw_trans_ * rotation_magnitude * sampleGaussian(1.0);  // xx
  noise_pose.y_ = config_.sigma_yy_ * translation_dist * sampleGaussian(1.0) + config_.sigma_yaw_trans_ * rotation_magnitude * sampleGaussian(1.0);  // yy
  noise_pose.z_ = config_.sigma_zz_ * sampleGaussian(1.0);                                                                                           // zz
  noise_pose.R_ = config_.sigma_roll_ * sampleGaussian(1.0);                                                                                         // RR
  noise_pose.P_ = config_.sigma_pitch_ * sampleGaussian(1.0);                                                                                        // PP
  // YY: proportional to rotation, plus a floor proportional to distance (heading drift)
  const float sigma_yaw_rot = config_.sigma_yaw_yaw_ * rotation_magnitude;
  const float sigma_yaw_dist = config_.sigma_yaw_per_m_ * translation_dist;
  noise_pose.Y_ = std::sqrt(sigma_yaw_rot * sigma_yaw_rot + sigma_yaw_dist * sigma_yaw_dist) * sampleGaussian(1.0);

  return noise_pose;
}

}  // namespace vineslam_core
