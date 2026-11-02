/**
 * @file node_keyframe_map.h
 * @brief Keyframe map of one topological node: the scan-to-map clouds of the SLAM keyframes that
 *        fall in the node, at their final poses (map frame), voxel filtered as the SLAM local map
 *        (corners 0.2 m, surfaces and outliers 0.4 m). Written by the SLAM at export, read by the
 *        localization to optimise against the map around the robot.
 *
 * File format (little endian): "VSNDMAP1", uint32 node index, the corners and the surfaces
 * (uint32 n, n x 3 float each).
 */

#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <string>
#include <vector>

namespace vineslam_core
{

struct NodeKeyframeMap
{
  uint32_t node_ = 0;                      ///< Topological node index
  std::vector<Eigen::Vector3f> corners_;   ///< Map frame [m]
  std::vector<Eigen::Vector3f> surfaces_;  ///< Surfaces and outliers, map frame [m]

  /** @brief File of node `node` in the folder of the node files */
  static std::string path(const std::string& folder, uint32_t node);

  /** @brief Writes the map (throws std::runtime_error if the file cannot be written) */
  void write(const std::string& path) const;

  /** @brief Reads a map; false if the file is missing or not a complete node keyframe map */
  bool read(const std::string& path);
};

}  // namespace vineslam_core
