#include <vineslam_core/algorithms/localization/particle.h>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace vineslam_core
{

Particle::Particle() : id_(-1), pose_(), transform_(), weight_(0.0f), previous_pose_(), previous_transform_()
{
}

Particle::Particle(int id, const Pose& pose, float weight) : id_(id), pose_(pose), weight_(weight), previous_pose_(pose)
{
  updateTransform();
  previous_transform_ = transform_;
}

void Particle::updateTransform()
{
  transform_ = pose_.toTf();
}

void Particle::storePreviousState()
{
  previous_pose_ = pose_;
  previous_transform_ = transform_;
}

void Particle::applyPoseIncrement(const Pose& pose_increment, bool store_previous)
{
  if (store_previous)
  {
    storePreviousState();
  }

  // Apply pose increment
  pose_ = pose_ + pose_increment;
  pose_.normalize();

  // Update corresponding transformation matrix
  updateTransform();
}

void Particle::applyTransformIncrement(const Tf& transform_increment, bool store_previous)
{
  if (store_previous)
  {
    storePreviousState();
  }

  // Apply transformation increment: T_new = T_current * T_increment
  transform_ = transform_ * transform_increment;

  // Update corresponding pose
  std::array<float, 9> rotation_array;
  std::array<float, 3> translation_array;

  // Extract rotation and translation from transformation matrix
  rotation_array = transform_.R_array_;
  translation_array = transform_.t_array_;

  // Create pose from transformation components, then rebuild the transform from it: the float
  // product above is not exactly orthonormal and would accumulate over thousands of increments
  pose_ = Pose(rotation_array, translation_array);
  pose_.normalize();
  updateTransform();
}

void Particle::reset()
{
  id_ = -1;
  pose_ = Pose();
  transform_ = Tf();
  weight_ = 0.0f;
  previous_pose_ = Pose();
  previous_transform_ = Tf();
}

bool Particle::isValid() const
{
  // Check if weight is valid (non-negative and finite)
  if (weight_ < 0.0f || !std::isfinite(weight_))
  {
    return false;
  }

  // Check if pose components are finite
  if (!std::isfinite(pose_.x_) || !std::isfinite(pose_.y_) || !std::isfinite(pose_.z_) || !std::isfinite(pose_.R_) || !std::isfinite(pose_.P_) || !std::isfinite(pose_.Y_))
  {
    return false;
  }

  // Check transformation matrix for NaN/Inf values
  for (int i = 0; i < 9; ++i)
  {
    if (!std::isfinite(transform_.R_array_[i]))
    {
      return false;
    }
  }

  for (int i = 0; i < 3; ++i)
  {
    if (!std::isfinite(transform_.t_array_[i]))
    {
      return false;
    }
  }

  return true;
}

float Particle::squaredDistanceTo(const Particle& other) const
{
  float dx = pose_.x_ - other.pose_.x_;
  float dy = pose_.y_ - other.pose_.y_;
  float dz = pose_.z_ - other.pose_.z_;
  return dx * dx + dy * dy + dz * dz;
}

float Particle::distance2DTo(const Particle& other) const
{
  float dx = pose_.x_ - other.pose_.x_;
  float dy = pose_.y_ - other.pose_.y_;
  return std::sqrt(dx * dx + dy * dy);
}

std::string Particle::toString() const
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3);
  oss << "Particle[" << id_ << "] ";
  oss << "pose=(" << pose_.x_ << ", " << pose_.y_ << ", " << pose_.z_ << ", ";
  oss << pose_.R_ << ", " << pose_.P_ << ", " << pose_.Y_ << ") ";
  oss << "weight=" << weight_;
  return oss.str();
}

void Particle::print(const std::string& prefix) const
{
  std::cout << prefix << toString() << std::endl;
}

}  // namespace vineslam_core
