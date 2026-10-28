/**
 * @file keyframes.cpp
 * @brief Keyframe selection and storage (see keyframes.h)
 */

#include <vineslam_core/algorithms/mapping/keyframes.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>

namespace vineslam_core
{

KeyframeSelector::KeyframeSelector(const KeyframeSelectorConfig& config) : config_(config)
{
}

float KeyframeSelector::distanceSinceLast(const Pose& pose) const
{
  if (!has_last_)
  {
    return 0.0f;
  }
  const float dx = pose.x_ - last_.x_, dy = pose.y_ - last_.y_, dz = pose.z_ - last_.z_;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

float KeyframeSelector::rotationSinceLast(const Pose& pose) const
{
  if (!has_last_)
  {
    return 0.0f;
  }
  return std::abs(std::remainder(pose.Y_ - last_.Y_, 2.0f * static_cast<float>(M_PI)));
}

KeyframeDecision KeyframeSelector::decide(const Pose& pose, float cluster_mass) const
{
  if (has_last_ && distanceSinceLast(pose) < config_.min_distance_ && rotationSinceLast(pose) < config_.min_rotation_)
  {
    return KeyframeDecision::NOT_MOVED;
  }
  return cluster_mass >= config_.min_cluster_mass_ ? KeyframeDecision::CREATE : KeyframeDecision::POSTPONED;
}

void KeyframeSelector::accepted(const Pose& pose)
{
  last_ = pose;
  has_last_ = true;
}

std::vector<size_t> selectNearbyKeyframes(const std::vector<Keyframe>& keyframes, float x, float y, float radius, float voxel)
{
  std::unordered_map<int64_t, size_t> latest;
  std::vector<size_t> ids;
  for (const auto& k : keyframes)
  {
    const Pose& p = k.map_pose_;
    if (std::hypot(p.x_ - x, p.y_ - y) > radius)
    {
      continue;
    }
    if (voxel <= 0.0f)
    {
      ids.push_back(k.id_);
      continue;
    }
    auto cell = [&](float v) { return static_cast<int64_t>(std::floor(v / voxel)) & 0x1FFFFF; };
    latest[(cell(p.x_) << 42) | (cell(p.y_) << 21) | cell(p.z_)] = k.id_;  // keyframes in id order: the latest wins
  }
  for (const auto& kv : latest)
  {
    ids.push_back(kv.second);
  }
  std::sort(ids.begin(), ids.end());
  return ids;
}

size_t KeyframeStore::add(Keyframe keyframe)
{
  keyframe.id_ = keyframes_.size();
  keyframe.map_pose_ = keyframe.pose_;  // until a pose graph corrects it
  keyframes_.push_back(std::move(keyframe));
  return keyframes_.back().id_;
}

}  // namespace vineslam_core
