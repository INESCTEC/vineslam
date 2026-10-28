/**
 * @file keyframes.h
 * @brief Keyframes of a mapping session: selection and storage (Fase 2, F2.1)
 *
 * A keyframe is a robot pose with the LiDAR scan used at that pose (features in the robot frame).
 * With the map built only from keyframe scans, the map is a function of the keyframes: once a
 * pose graph corrects their poses (F2.2/F2.3) it can be rebuilt from them.
 *
 * The store keeps only the keyframes' metadata (poses, node); their scans live with the
 * topological map node that contains them (KeyframeCloudStore, v3 S5), so that they are written
 * to file and released with that node and the memory does not grow with time.
 */

#pragma once

#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace vineslam_core
{

/** @brief One keyframe: pose and the node holding its scan */
struct Keyframe
{
  size_t id_ = 0;
  double stamp_ = 0.0;         ///< Time of the update that created it [s]
  Pose pose_;                  ///< Particle filter estimate after that update (map frame)
  Pose map_pose_;              ///< Current pose for the maps: pose_ until a pose graph corrects it
  uint32_t node_ = 0;          ///< Topological map node holding its scan (KeyframeCloudStore)
  float cluster_mass_ = 1.0f;  ///< Weight fraction of the dominant particle cluster
  float spread_xy_ = 0.0f;     ///< Particle spread in x/y [m]
  float spread_yaw_ = 0.0f;    ///< Particle spread in yaw [rad]
};

/** @brief Configuration of KeyframeSelector */
struct KeyframeSelectorConfig
{
  float min_distance_ = 1.0f;      ///< Translation since the last keyframe that triggers a new one [m]
  float min_rotation_ = 0.1745f;   ///< Yaw change since the last keyframe that triggers a new one [rad] (10 deg)
  float min_cluster_mass_ = 0.9f;  ///< Particle filter must be unimodal: dominant cluster weight fraction at least this
};

/** @brief Decision of KeyframeSelector::decide() */
enum class KeyframeDecision : uint8_t
{
  CREATE = 0,
  NOT_MOVED = 1,  ///< Below min_distance_ and min_rotation_
  POSTPONED = 2,  ///< Moved enough, but the particle filter is not unimodal: try again at the next update
};

/**
 * @class KeyframeSelector
 * @brief Decides when a new keyframe is created
 */
class KeyframeSelector
{
public:
  explicit KeyframeSelector(const KeyframeSelectorConfig& config = KeyframeSelectorConfig{});

  /** @brief The first call always creates (if unimodal); then motion since the last accepted keyframe */
  KeyframeDecision decide(const Pose& pose, float cluster_mass) const;

  /** @brief Records the pose of the keyframe just created */
  void accepted(const Pose& pose);

  /** @brief Translation since the last keyframe [m] (0 before the first) */
  float distanceSinceLast(const Pose& pose) const;

  /** @brief Absolute yaw change since the last keyframe [rad] (0 before the first) */
  float rotationSinceLast(const Pose& pose) const;

  const KeyframeSelectorConfig& getConfig() const
  {
    return config_;
  }

private:
  KeyframeSelectorConfig config_;
  bool has_last_ = false;
  Pose last_;
};

/**
 * @class KeyframeStore
 * @brief Keyframes of the session, in creation order (id = index)
 */
class KeyframeStore
{
public:
  /** @brief Stores the keyframe, assigning the next id (map_pose_ = pose_); returns it */
  size_t add(Keyframe keyframe);

  size_t size() const
  {
    return keyframes_.size();
  }

  bool empty() const
  {
    return keyframes_.empty();
  }

  const Keyframe& at(size_t id) const
  {
    return keyframes_.at(id);
  }

  const Keyframe& back() const
  {
    return keyframes_.back();
  }

  /** @brief Updates the pose used by the maps (pose graph correction) */
  void setMapPose(size_t id, const Pose& pose)
  {
    keyframes_.at(id).map_pose_ = pose;
  }

  const std::vector<Keyframe>& all() const
  {
    return keyframes_;
  }

private:
  std::vector<Keyframe> keyframes_;
};

/**
 * @brief Keyframes near a position, one per voxel of their positions (the latest in each), as
 *        LeGO-LOAM's surrounding key poses (radius search, then a 1 m voxel filter)
 * @param keyframes All keyframes (map_pose_ is used)
 * @param radius Horizontal distance to (x, y) [m]
 * @param voxel Voxel of the keyframe positions [m]; <= 0 keeps every keyframe within the radius
 * @return Ids, ascending
 */
std::vector<size_t> selectNearbyKeyframes(const std::vector<Keyframe>& keyframes, float x, float y, float radius, float voxel);

}  // namespace vineslam_core
