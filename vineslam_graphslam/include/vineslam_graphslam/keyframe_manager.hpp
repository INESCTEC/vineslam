#pragma once

#include <gtsam/geometry/Pose3.h>
#include <rclcpp/time.hpp>
#include <deque>
#include <unordered_map>

namespace gtsam_slam
{

struct KeyframeData
{
  gtsam::Key key;
  gtsam::Pose3 pose;
  rclcpp::Time timestamp;
  bool has_gps;
  bool has_lidar_features;
};

class KeyframeManager
{
public:
  KeyframeManager();
  ~KeyframeManager() = default;

  // Keyframe management
  gtsam::Key addKeyframe(const gtsam::Pose3& pose, const rclcpp::Time& timestamp);
  bool shouldCreateKeyframe(const gtsam::Pose3& current_pose, const gtsam::Pose3& last_keyframe_pose, double distance_threshold, double rotation_threshold) const;

  // Getters
  gtsam::Key getCurrentKey() const;
  gtsam::Key getLastKey() const;
  KeyframeData getKeyframe(gtsam::Key key) const;
  std::vector<gtsam::Key> getAllKeys() const;
  size_t getNumKeyframes() const;
  void setKeyframeHasGPS(gtsam::Key key, bool has_gps);

  // Loop closure detection (future expansion)
  std::vector<gtsam::Key> findLoopClosureCandidates(gtsam::Key query_key, double distance_threshold) const;

  // Marginalization (for sliding window)
  void marginalizeOldKeyframes(size_t max_keyframes);

private:
  std::deque<KeyframeData> keyframes_;
  std::unordered_map<gtsam::Key, size_t> key_to_index_;
  gtsam::Key next_key_;

  // Helper functions
  double computeDistance(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2) const;
  double computeRotationAngle(const gtsam::Pose3& pose1, const gtsam::Pose3& pose2) const;
};

}  // namespace gtsam_slam
