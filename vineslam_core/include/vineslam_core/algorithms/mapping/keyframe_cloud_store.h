/**
 * @file keyframe_cloud_store.h
 * @brief Keyframe scans grouped by topological map node, written and released with it (v3 S5)
 *
 * The topological map keeps the memory roughly constant by writing the nodes far from the robot
 * to file and releasing them (TopologicalMap::detachNodes / writeAndReleaseNodes). The keyframe
 * scans follow the same life cycle: each keyframe belongs to the node containing its pose; when
 * that node is released its keyframes' clouds are written to keyframes_<node>.bin next to the
 * node's map file and freed, and they are read back when the robot returns. Only the keyframes'
 * metadata (KeyframeStore) stays in memory for the whole session.
 *
 * Threading: detach(), load() and the accessors run on the thread that uses the store;
 * writeAndRelease() may run on another thread (it only touches the detached clouds and the
 * pending-write set), as TopologicalMap::writeAndReleaseNodes().
 */

#pragma once

#include <vineslam_core/data_structures/features/feature.h>

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace vineslam_core
{

/** @brief Scan of one keyframe, robot frame */
struct KeyframeClouds
{
  size_t id_ = 0;
  std::vector<Eigen::Vector3f> lego_corners_;   ///< Scan-to-map corners (voxel filtered)
  std::vector<Eigen::Vector3f> lego_surfaces_;  ///< Scan-to-map surfaces: less flat (voxel filtered)
  std::vector<Eigen::Vector3f> lego_outliers_;  ///< Scan-to-map outliers (voxel filtered): in the local map, not in loop registration (LeGO-LOAM)
  std::vector<Corner> corners_;                 ///< Particle filter features, to rebuild the topological map
  std::vector<Planar> planars_;
  std::vector<Point> ground_;
};

/**
 * @class KeyframeCloudStore
 * @brief Keyframe scans per topological node, resident or on file
 */
class KeyframeCloudStore
{
public:
  /** @param folder Folder of the node files (the topological map's grid map folder) */
  explicit KeyframeCloudStore(const std::string& folder);

  /**
   * @brief Adds a keyframe scan to a node
   * @return false if the node has a file that is not loaded (call load() first): nothing is added
   */
  bool add(uint32_t node, float node_x, float node_y, KeyframeClouds clouds);

  bool isResident(uint32_t node) const
  {
    return resident_.count(node) > 0;
  }

  /** @brief Whether the node's keyframes are on file only */
  bool isOnFile(uint32_t node) const
  {
    return resident_.count(node) == 0 && on_file_.count(node) > 0;
  }

  /** @brief The scan of a resident keyframe, nullptr if not resident */
  const KeyframeClouds* find(uint32_t node, size_t id) const;

  /** @brief Scans of a resident node, nullptr if not resident */
  const std::unordered_map<size_t, KeyframeClouds>* node(uint32_t node) const;

  /** @brief Every node with keyframes (resident or on file) and its centre */
  const std::unordered_map<uint32_t, Eigen::Vector2f>& nodes() const
  {
    return centres_;
  }

  /** @brief Keyframes of one node removed from the store, to be written and freed */
  struct Detached
  {
    uint32_t node_ = 0;
    std::vector<KeyframeClouds> clouds_;
  };

  /**
   * @brief Removes a resident node's scans from memory (first half of the release)
   *
   * The node is marked on file and pending until writeAndRelease() writes it; load() refuses a
   * pending node.
   */
  Detached detach(uint32_t node);

  /** @brief Writes the detached scans to the node's file and frees them (any thread) */
  void writeAndRelease(Detached& detached);

  /** @brief Whether a detached node is still being written */
  bool isWritePending(uint32_t node) const;

  /**
   * @brief Reads a node's scans back from its file
   * @return false if the node is resident, has no file or is still being written
   */
  bool load(uint32_t node);

  /** @brief Resident keyframes (all nodes) */
  size_t residentKeyframes() const;

  /** @brief File of a node */
  std::string path(uint32_t node) const;

  /** @brief Writes / reads a node file (format: see the .cpp); readFile() returns false on any error */
  static void writeFile(const std::string& path, const std::vector<KeyframeClouds>& clouds);
  static bool readFile(const std::string& path, std::vector<KeyframeClouds>& clouds);

private:
  std::string folder_;
  std::unordered_map<uint32_t, std::unordered_map<size_t, KeyframeClouds>> resident_;
  std::set<uint32_t> on_file_;
  std::unordered_map<uint32_t, Eigen::Vector2f> centres_;
  mutable std::mutex pending_mtx_;
  std::set<uint32_t> pending_;
};

}  // namespace vineslam_core
