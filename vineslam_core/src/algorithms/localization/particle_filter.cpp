#include <vineslam_core/algorithms/localization/particle_filter.h>

#include <Eigen/Dense>

#include <cmath>
#include <numeric>
#include <algorithm>
#include <random>
#include <iostream>

namespace vineslam_core
{

ParticleFilter::ParticleFilter(const ParticleFilterConfig& config) : config_(config), initialized_(false), motion_step_count_(0)
{
  seedGenerator();
  initializeMotionModels();
  initializeResamplingAlgorithms();
}

void ParticleFilter::initialize(const Pose& initial_pose, const Pose* initial_uncertainty)
{
  Pose uncertainty = (initial_uncertainty) ? *initial_uncertainty : config_.initial_uncertainty_;

  initializeParticles(initial_pose, uncertainty);

  last_update_pose_ = initial_pose;
  motion_step_count_ = 0;
  initialized_ = true;

  updateStats();
}

void ParticleFilter::predict(const Pose& odometry_increment)
{
  if (!initialized_)
  {
    std::cerr << "ParticleFilter::predict() called but filter not initialized!" << std::endl;
    return;
  }

  // Apply motion model based on configuration
  switch (config_.motion_model_type_)
  {
    case MotionModelType::ODOMETRY_2D:
    case MotionModelType::ODOMETRY_2D_IMU_ATTITUDE:  // no attitude given: plain 2D model
      if (motion_model_2d_)
      {
        motion_model_2d_->applyMotionModel(odometry_increment, particles_);
      }
      break;

    case MotionModelType::ODOMETRY_3D:
      if (motion_model_3d_)
      {
        motion_model_3d_->applyMotionModel(odometry_increment, particles_);
      }
      break;
  }

  motion_step_count_++;
}

void ParticleFilter::predict(const Pose& odometry_increment, float roll, float pitch)
{
  if (config_.motion_model_type_ != MotionModelType::ODOMETRY_2D_IMU_ATTITUDE)
  {
    predict(odometry_increment);
    return;
  }

  if (!initialized_)
  {
    std::cerr << "ParticleFilter::predict() called but filter not initialized!" << std::endl;
    return;
  }

  motion_model_2d_->applyMotionModelWithAttitude(odometry_increment, roll, pitch, particles_);
  motion_step_count_++;
}

bool ParticleFilter::update(bool force_update)
{
  if (!initialized_)
  {
    std::cerr << "ParticleFilter::update() called but filter not initialized!" << std::endl;
    return false;
  }

  // Calculate current pose estimate to check motion thresholds
  Pose current_pose = getEstimatedPose();

  // Check if update should be triggered
  bool should_update = force_update || shouldTriggerUpdate(current_pose);  // || (config_.force_update_interval_ > 0 && motion_step_count_ % config_.force_update_interval_ == 0);

  if (!should_update)
  {
    clearMeasurementModels();
    return false;
  }

  // Apply all measurement models
  applyMeasurementModels();

  // Normalize weights
  if (!normalizeWeights())
  {
    std::cerr << "ParticleFilter::update() failed to normalize weights!" << std::endl;
    return false;
  }

  // Perform resampling
  bool resampled = performResampling();

  // Clear measurement models for next cycle
  clearMeasurementModels();

  // Update last update pose
  last_update_pose_ = current_pose;

  // Update statistics
  stats_.total_updates_++;
  stats_.resample_count_ += resampled ? 1 : 0;
  if (force_update || (config_.force_update_interval_ > 0 && motion_step_count_ % config_.force_update_interval_ == 0))
  {
    stats_.forced_updates_++;
  }

  updateStats();

  return true;
}

void ParticleFilter::addMeasurementModel(std::shared_ptr<MeasurementModelBase> measurement_model)
{
  if (measurement_model)
  {
    measurement_models_.push_back(measurement_model);
  }
}

void ParticleFilter::clearMeasurementModels()
{
  measurement_models_.clear();
}

Pose ParticleFilter::getEstimatedPose() const
{
  if (!initialized_ || particles_.empty())
  {
    return Pose();
  }

  Pose pose;
  Pose uncertainty;
  calculatePoseEstimate(pose, uncertainty);
  return pose;
}

Pose ParticleFilter::getBestParticlePose() const
{
  if (!initialized_ || particles_.empty())
  {
    return Pose();
  }

  Pose pose;
  double best_weight = 0;
  for (const auto& particle : particles_)
  {
    if (particle.weight_ > best_weight)
    {
      best_weight = particle.weight_;
      pose = particle.pose_;
    }
  }

  return pose;
}

void ParticleFilter::getEstimatedPoseWithUncertainty(Pose& pose, Pose& uncertainty) const
{
  if (!initialized_ || particles_.empty())
  {
    pose = Pose();
    uncertainty = Pose();
    return;
  }

  calculatePoseEstimate(pose, uncertainty);
}

std::vector<Particle> ParticleFilter::getParticles() const
{
  return particles_;
}

void ParticleFilter::shiftParticles(const Pose& delta)
{
  for (auto& particle : particles_)
  {
    Pose& p = particle.pose_;
    p.x_ += delta.x_;
    p.y_ += delta.y_;
    p.z_ += delta.z_;
    p.R_ = std::remainder(p.R_ + delta.R_, 2.0f * static_cast<float>(M_PI));
    p.P_ = std::remainder(p.P_ + delta.P_, 2.0f * static_cast<float>(M_PI));
    p.Y_ = std::remainder(p.Y_ + delta.Y_, 2.0f * static_cast<float>(M_PI));
    particle.updateTransform();
  }
}

void ParticleFilter::applyRigidCorrection(const Pose& pivot, float dx, float dy, float dz, float dyaw)
{
  const float c = std::cos(dyaw), s = std::sin(dyaw);
  for (auto& particle : particles_)
  {
    Pose& p = particle.pose_;
    const float rx = p.x_ - pivot.x_, ry = p.y_ - pivot.y_;
    p.x_ = pivot.x_ + c * rx - s * ry + dx;
    p.y_ = pivot.y_ + s * rx + c * ry + dy;
    p.z_ += dz;
    p.Y_ = std::remainder(p.Y_ + dyaw, 2.0f * static_cast<float>(M_PI));
    particle.updateTransform();
  }
}

namespace
{
Eigen::Matrix3f rotation(const Pose& p)
{
  std::array<float, 9> R;
  p.toRotMatrix(R);
  return Eigen::Map<const Eigen::Matrix<float, 3, 3, Eigen::RowMajor>>(R.data());
}
}  // namespace

void ParticleFilter::applyCorrection(const Pose& from, const Pose& to)
{
  const Eigen::Matrix3f Rc = rotation(to) * rotation(from).transpose();
  const Eigen::Vector3f tc = Eigen::Vector3f(to.x_, to.y_, to.z_) - Rc * Eigen::Vector3f(from.x_, from.y_, from.z_);
  for (auto& particle : particles_)
  {
    Pose& p = particle.pose_;
    const Eigen::Matrix<float, 3, 3, Eigen::RowMajor> R = Rc * rotation(p);
    const Eigen::Vector3f t = Rc * Eigen::Vector3f(p.x_, p.y_, p.z_) + tc;
    std::array<float, 9> r;
    std::copy(R.data(), R.data() + 9, r.begin());
    p = Pose(r, { t.x(), t.y(), t.z() });
    particle.updateTransform();
  }
}

const std::vector<Particle>& ParticleFilter::getParticlesRef() const
{
  return particles_;
}

ParticleFilterStats ParticleFilter::getStats() const
{
  updateStats();
  return stats_;
}

void ParticleFilter::updateConfig(const ParticleFilterConfig& config)
{
  config_ = config;

  // Reinitialize components
  seedGenerator();
  initializeMotionModels();
  initializeResamplingAlgorithms();

  // If particle count changed, need to reinitialize
  if (initialized_ && particles_.size() != config_.num_particles_)
  {
    Pose current_pose = getEstimatedPose();
    initialize(current_pose);
  }
}

ParticleFilterConfig ParticleFilter::getConfig() const
{
  return config_;
}

void ParticleFilter::reset(const Pose& new_pose, const Pose* new_uncertainty)
{
  initialize(new_pose, new_uncertainty);
}

bool ParticleFilter::isInitialized() const
{
  return initialized_;
}

void ParticleFilter::initializeParticles(const Pose& initial_pose, const Pose& uncertainty)
{
  particles_.resize(config_.num_particles_);

  for (size_t i = 0; i < config_.num_particles_; ++i)
  {
    // Sample pose around initial estimate
    Pose sampled_pose;
    sampled_pose.x_ = initial_pose.x_ + sampleNormal(0.0f, uncertainty.x_);
    sampled_pose.y_ = initial_pose.y_ + sampleNormal(0.0f, uncertainty.y_);
    sampled_pose.z_ = initial_pose.z_ + sampleNormal(0.0f, uncertainty.z_);
    sampled_pose.R_ = initial_pose.R_ + sampleNormal(0.0f, uncertainty.R_);
    sampled_pose.P_ = initial_pose.P_ + sampleNormal(0.0f, uncertainty.P_);
    sampled_pose.Y_ = initial_pose.Y_ + sampleNormal(0.0f, uncertainty.Y_);

    // Normalize angles
    sampled_pose.normalize();

    // Create particle with uniform weight
    float uniform_weight = 1.0f / static_cast<float>(config_.num_particles_);
    particles_[i] = Particle(static_cast<int>(i), sampled_pose, uniform_weight);
  }
}

void ParticleFilter::initializeMotionModels()
{
  motion_model_2d_ = std::make_unique<OdometryMotionModel2D>(config_.motion_2d_config_);
  motion_model_3d_ = std::make_unique<OdometryMotionModel3D>(config_.motion_3d_config_);
}

void ParticleFilter::initializeResamplingAlgorithms()
{
  systematic_resampler_ = std::make_unique<SystematicResampling>(config_.systematic_resampling_config_);
  low_variance_resampler_ = std::make_unique<LowVarianceResampling>();

  // Set random seed for low variance resampler
  if (low_variance_resampler_)
  {
    low_variance_resampler_->setSeed(config_.random_seed_);
  }
}

void ParticleFilter::applyMeasurementModels()
{
  // Apply each measurement model to all particles
  for (auto& model : measurement_models_)
  {
    if (model)
    {
      model->applyMeasurementModel(particles_);
    }
  }
}

bool ParticleFilter::normalizeWeights()
{
  if (particles_.empty())
  {
    return false;
  }

  // Calculate sum of weights
  float weight_sum = 0.0f;
  for (const auto& particle : particles_)
  {
    weight_sum += particle.weight_;
  }

  // Check for valid sum
  if (weight_sum <= 0.0f || !std::isfinite(weight_sum))
  {
    // Set uniform weights if all weights are invalid
    float uniform_weight = 1.0f / static_cast<float>(particles_.size());
    for (auto& particle : particles_)
    {
      particle.weight_ = uniform_weight;
    }
    return false;
  }

  // Normalize weights to sum to 1.0
  for (auto& particle : particles_)
  {
    particle.weight_ /= weight_sum;
  }

  return true;
}

bool ParticleFilter::performResampling()
{
  bool resampled = false;

  switch (config_.resampling_type_)
  {
    case ResamplingType::LOW_VARIANCE:
      if (low_variance_resampler_)
      {
        low_variance_resampler_->resample(particles_);
        resampled = true;  // Low variance always resamples
      }
      break;

    case ResamplingType::SYSTEMATIC:
      if (systematic_resampler_)
      {
        resampled = systematic_resampler_->resample(particles_);
      }
      break;
  }

  return resampled;
}

bool ParticleFilter::shouldTriggerUpdate(const Pose& current_pose) const
{
  // Calculate motion since last update
  float translation_distance = last_update_pose_.distance(current_pose);
  float rotation_distance = std::abs(last_update_pose_.Y_ - current_pose.Y_);

  // Normalize rotation distance
  while (rotation_distance > M_PI)
    rotation_distance -= 2.0f * M_PI;
  while (rotation_distance < -M_PI)
    rotation_distance += 2.0f * M_PI;
  rotation_distance = std::abs(rotation_distance);

  return (translation_distance >= config_.min_translation_update_) || (rotation_distance >= config_.min_rotation_update_);
}

void ParticleFilter::updateStats() const
{
  if (particles_.empty())
  {
    stats_ = ParticleFilterStats();
    return;
  }

  // Calculate effective sample size
  stats_.effective_sample_size_ = SystematicResampling::calculateEffectiveSampleSize(particles_);

  // Get resampling stats if systematic resampler was used
  if (config_.resampling_type_ == ResamplingType::SYSTEMATIC && systematic_resampler_)
  {
    float eff_size;
    int duplicate_count;
    systematic_resampler_->getLastResamplingStats(eff_size, stats_.last_resampled_, duplicate_count);
    stats_.duplicate_particle_count_ = duplicate_count;
  }

  // Calculate pose estimate and uncertainty
  calculatePoseEstimate(stats_.estimated_pose_, stats_.pose_uncertainty_);

  // Calculate weight statistics
  std::vector<float> weights;
  weights.reserve(particles_.size());
  for (const auto& particle : particles_)
  {
    weights.push_back(particle.weight_);
  }

  auto minmax = std::minmax_element(weights.begin(), weights.end());
  stats_.min_weight_ = *minmax.first;
  stats_.max_weight_ = *minmax.second;

  // Calculate weight variance
  float mean_weight = std::accumulate(weights.begin(), weights.end(), 0.0f) / weights.size();
  float variance = 0.0f;
  for (float weight : weights)
  {
    variance += (weight - mean_weight) * (weight - mean_weight);
  }
  stats_.weight_variance_ = variance / weights.size();
}

void ParticleFilter::calculatePoseEstimate(Pose& pose, Pose& uncertainty) const
{
  if (particles_.empty())
  {
    pose = Pose();
    uncertainty = Pose();
    return;
  }

  // Calculate weighted mean pose (similar to original Pose constructor from vector)
  Pose mean_pose(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  Pose mean_cos(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  Pose mean_sin(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

  float total_weight = 0.0f;

  for (const auto& particle : particles_)
  {
    float weight = particle.weight_;
    total_weight += weight;

    // Weighted linear components
    mean_pose.x_ += particle.pose_.x_ * weight;
    mean_pose.y_ += particle.pose_.y_ * weight;
    mean_pose.z_ += particle.pose_.z_ * weight;

    // Weighted circular components (using complex representation)
    mean_cos.R_ += std::cos(particle.pose_.R_) * weight;
    mean_sin.R_ += std::sin(particle.pose_.R_) * weight;
    mean_cos.P_ += std::cos(particle.pose_.P_) * weight;
    mean_sin.P_ += std::sin(particle.pose_.P_) * weight;
    mean_cos.Y_ += std::cos(particle.pose_.Y_) * weight;
    mean_sin.Y_ += std::sin(particle.pose_.Y_) * weight;
  }

  if (total_weight > 0.0f)
  {
    // Normalize by total weight
    mean_pose.x_ /= total_weight;
    mean_pose.y_ /= total_weight;
    mean_pose.z_ /= total_weight;

    // Calculate angular means
    mean_pose.R_ = std::atan2(mean_sin.R_ / total_weight, mean_cos.R_ / total_weight);
    mean_pose.P_ = std::atan2(mean_sin.P_ / total_weight, mean_cos.P_ / total_weight);
    mean_pose.Y_ = std::atan2(mean_sin.Y_ / total_weight, mean_cos.Y_ / total_weight);
  }

  pose = mean_pose;

  // Calculate uncertainty (weighted standard deviation)
  Pose variance(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

  for (const auto& particle : particles_)
  {
    float weight = particle.weight_;

    variance.x_ += weight * (particle.pose_.x_ - mean_pose.x_) * (particle.pose_.x_ - mean_pose.x_);
    variance.y_ += weight * (particle.pose_.y_ - mean_pose.y_) * (particle.pose_.y_ - mean_pose.y_);
    variance.z_ += weight * (particle.pose_.z_ - mean_pose.z_) * (particle.pose_.z_ - mean_pose.z_);

    // Angular differences (handle wraparound)
    float roll_diff = particle.pose_.R_ - mean_pose.R_;
    while (roll_diff > M_PI)
      roll_diff -= 2.0f * M_PI;
    while (roll_diff < -M_PI)
      roll_diff += 2.0f * M_PI;
    variance.R_ += weight * roll_diff * roll_diff;

    float pitch_diff = particle.pose_.P_ - mean_pose.P_;
    while (pitch_diff > M_PI)
      pitch_diff -= 2.0f * M_PI;
    while (pitch_diff < -M_PI)
      pitch_diff += 2.0f * M_PI;
    variance.P_ += weight * pitch_diff * pitch_diff;

    float yaw_diff = particle.pose_.Y_ - mean_pose.Y_;
    while (yaw_diff > M_PI)
      yaw_diff -= 2.0f * M_PI;
    while (yaw_diff < -M_PI)
      yaw_diff += 2.0f * M_PI;
    variance.Y_ += weight * yaw_diff * yaw_diff;
  }

  if (total_weight > 0.0f)
  {
    // Convert variance to standard deviation
    uncertainty.x_ = std::sqrt(variance.x_ / total_weight);
    uncertainty.y_ = std::sqrt(variance.y_ / total_weight);
    uncertainty.z_ = std::sqrt(variance.z_ / total_weight);
    uncertainty.R_ = std::sqrt(variance.R_ / total_weight);
    uncertainty.P_ = std::sqrt(variance.P_ / total_weight);
    uncertainty.Y_ = std::sqrt(variance.Y_ / total_weight);
  }
}

void ParticleFilter::seedGenerator()
{
  generator_.seed(config_.random_seed_ != 0 ? config_.random_seed_ : std::random_device{}());
}

float ParticleFilter::sampleNormal(float mean, float std_dev) const
{
  std::normal_distribution<float> distribution(mean, std_dev);
  return distribution(generator_);
}

}  // namespace vineslam_core
