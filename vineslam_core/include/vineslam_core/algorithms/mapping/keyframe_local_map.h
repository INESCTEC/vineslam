/**
 * @file keyframe_local_map.h
 * @brief Local map made of the clouds of the latest keyframes, as LeGO-LOAM's scan-to-map step
 *
 * Every keyframe keeps its corner and surface clouds (robot frame, already voxel filtered). The
 * local map is the clouds of the latest keyframes at their current poses, voxel filtered again
 * (centroid of each voxel, as pcl::VoxelGrid), with a kd-tree per cloud. Nothing is averaged
 * across keyframes, so the map can be rebuilt whenever the poses change.
 */

#pragma once

#include <vineslam_core/algorithms/mapping/kd_tree.h>

#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

namespace vineslam_core
{

/**
 * @brief Centroid of the points of every voxel (pcl::VoxelGrid semantics: voxels of edge `leaf`
 * on the global grid, output ordered by voxel index)
 */
std::vector<Eigen::Vector3f> voxelCentroids(const std::vector<Eigen::Vector3f>& points, float leaf);

/**
 * @class VoxelMapAccumulator
 * @brief Global map of the keyframe clouds: running centroid of the points of every voxel
 *
 * Incremental (each keyframe costs its own points) and bounded by the mapped volume, for display and
 * export, as LeGO-LOAM's global map. Points added are not moved afterwards.
 */
class VoxelMapAccumulator
{
public:
  explicit VoxelMapAccumulator(float leaf) : leaf_(leaf)
  {
  }

  void add(const std::vector<Eigen::Vector3f>& points);

  /** @brief Centroid of every voxel */
  std::vector<Eigen::Vector3f> points() const;

  size_t size() const
  {
    return voxels_.size();
  }

private:
  struct Voxel
  {
    Eigen::Vector3d sum_ = Eigen::Vector3d::Zero();
    uint32_t n_ = 0;
  };
  float leaf_;
  std::unordered_map<uint64_t, Voxel> voxels_;
};

/** @brief Configuration of KeyframeLocalMap (LeGO-LOAM values) */
struct KeyframeLocalMapConfig
{
  size_t keyframes_ = 50;      ///< Latest keyframes in the local map
  float corner_leaf_ = 0.2f;   ///< Voxel of the corner map [m]
  float surface_leaf_ = 0.4f;  ///< Voxel of the surface map [m]
};

/**
 * @class KeyframeLocalMap
 * @brief The latest keyframes' corner and surface clouds, as two kd-trees in the map frame
 */
class KeyframeLocalMap
{
public:
  explicit KeyframeLocalMap(const KeyframeLocalMapConfig& config = KeyframeLocalMapConfig());

  /** @brief Adds a keyframe (clouds in the robot frame); the oldest beyond the window is dropped */
  void addKeyframe(const Eigen::Isometry3f& pose, std::vector<Eigen::Vector3f> corners, std::vector<Eigen::Vector3f> surfaces);

  /** @brief Rebuilds the map clouds and their kd-trees from the keyframes at their poses */
  void build();

  /** @brief A keyframe of an external store (KeyframeCloudStore): pose and clouds, not copied */
  struct Source
  {
    Eigen::Isometry3f pose_;
    const std::vector<Eigen::Vector3f>* corners_;
    const std::vector<Eigen::Vector3f>* surfaces_;
    const std::vector<Eigen::Vector3f>* outliers_ = nullptr;  ///< Added to the surfaces (LeGO-LOAM), may be null
  };

  /** @brief Rebuilds the map from the given keyframes instead of the internal window */
  void build(const std::vector<Source>& keyframes);

  /** @brief The map clouds of the last build (for display) */
  std::vector<Eigen::Vector3f> points() const;

  size_t keyframes() const
  {
    return keyframes_.size();
  }

  const KdTree3& corners() const
  {
    return corner_tree_;
  }

  const KdTree3& surfaces() const
  {
    return surface_tree_;
  }

private:
  struct Keyframe
  {
    Eigen::Isometry3f pose_;
    std::vector<Eigen::Vector3f> corners_, surfaces_;
  };

  KeyframeLocalMapConfig config_;
  std::deque<Keyframe> keyframes_;
  KdTree3 corner_tree_, surface_tree_;
};

}  // namespace vineslam_core
