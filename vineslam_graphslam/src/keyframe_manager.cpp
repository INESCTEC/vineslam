#include "vineslam_graphslam/keyframe_manager.hpp"
#include <cmath>

namespace gtsam_slam
{

KeyframeManager::KeyframeManager() : next_key_(0)
{
}

gtsam::Key KeyframeManager::addKeyframe(const gtsam::Pose3& pose, const rclcpp::Time& timestamp)
{
  KeyframeData keyframe_data;
  keyframe_data.key = next_key_;
  keyframe_data.pose = pose;
  keyframe_data.timestamp = timestamp;
  keyframe_data.has_gps = false;  // Will be set when GPS factor is added
  keyframe_data.has_lidar_features = false;

  keyframes_.push_back(keyframe_data);
  key_to_index_[next_key_] = keyframes_.size() - 1;

  return next_key_++;
}

bool KeyframeManager::shouldCreateKeyframe(const gtsam::Pose3& current_pose, const gtsam::Pose3& last_keyframe_pose, double distance_threshold, double rotation_threshold) const
{
  double distance = computeDistance(current_pose, last_keyframe_pose);
  double rotation = computeRotationAngle(current_pose, last_keyframe_pose);

  return (distance > distance_threshold || rotation > rotation_threshold);
}

gtsam::Key KeyframeManager::getCurrentKey() const
{
  return next_key_ - 1;
}

gtsam::Key KeyframeManager::getLastKey() const
{
  if (keyframes_.empty())
  {
    throw std::runtime_error("No keyframes available");
  }
  return keyframes_.back().key;
}

KeyframeData KeyframeManager::getKeyframe(gtsam::Key key) const
{
  auto it = key_to_index_.find(key);
  if (it == key_to_index_.end())
  {
    throw std::runtime_error("Keyframe not found");
  }
  return keyframes_[it->second];
}

std::vector<gtsam::Key> KeyframeManager::getAllKeys() const
{
  std::vector<gtsam::Key> keys;
  for (const auto& keyframe : keyframes_)
  {
    keys.push_back(keyframe.key);
  }
  return keys;
}

size_t KeyframeManager::getNumKeyframes() const
{
  return keyframes_.size();
}

void KeyframeManager::setKeyframeHasGPS(gtsam::Key key, bool has_gps)
{
  auto it = key_to_index_.find(key);
  if (it != key_to_index_.end())
  {
    keyframes_[it->second].has_gps = has_gps;
  }
}

std::vector<gtsam::Key> KeyframeManager::findLoopClosureCandidates(gtsam::Key query_key, double distance_threshold) const
{
  std::vector<gtsam::Key> candidates;

  auto query_it = key_to_index_.find(query_key);
  if (query_it == key_to_index_.end())
  {
    return candidates;
  }

  const KeyframeData& query_keyframe = keyframes_[query_it->second];

  for (const auto& keyframe : keyframes_)
  {
    if (keyframe.key == query_key)
      continue;

    double distance = computeDistance(keyframe.pose, query_keyframe.pose);
    if (distance < distance_threshold)
    {
      candidates.push_back(keyframe.key);
    }
  }

  return candidates;
}

void KeyframeManager::marginalizeOldKeyframes(size_t max_keyframes)
{
  if (keyframes_.size() <= max_keyframes)
  {
    return;
  }

  size_t num_to_remove = keyframes_.size() - max_keyframes;

  for (size_t i = 0; i < num_to_remove; ++i)
  {
    gtsam::Key key = keyframes_[i].key;
    key_to_index_.erase(key);
  }

  keyframes_.erase(keyframes_.begin(), keyframes_.begin() + num_to_remove);

  // Update indices
  key_to_index_.clear();
  for (size_t i = 0; i < keyframes_.size(); ++i)
  {
    key_to_index_[keyframes_[i].key] = i;
  }
}

double KeyframeManager::computeDistance(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2) const
{
  gtsam::Point3 diff = pose1.translation() - pose2.translation();
  return diff.norm();
}

double KeyframeManager::computeRotationAngle(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2) const
{
  gtsam::Rot3 relative_rotation = pose1.rotation().inverse() * pose2.rotation();
  return std::abs(relative_rotation.axisAngle().second);
}

}  // namespace gtsam_slam
