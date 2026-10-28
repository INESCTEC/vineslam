/**
 * @file icp.h
 * @brief Point-to-point ICP for loop closure registration (v3 S7), as LeGO-LOAM's pcl::IterativeClosestPoint
 *
 * LeGO-LOAM registers the latest keyframe against the submap of the loop candidate with PCL's
 * point-to-point ICP (max correspondence distance 100 m, 100 iterations) and accepts the loop if
 * the fitness score (mean squared distance of the source points to their nearest target point)
 * is below 0.3. The large correspondence distance lets it absorb metres of drift, where the
 * scan-to-map optimiser (neighbours within 1 m) would not converge.
 */

#pragma once

#include <vineslam_core/algorithms/mapping/kd_tree.h>

#include <Eigen/Geometry>

#include <cstddef>
#include <vector>

namespace vineslam_core
{

/** @brief Configuration of icpPointToPoint() (LeGO-LOAM values) */
struct IcpConfig
{
  float max_correspondence_ = 100.0f;  ///< Pairs farther than this are ignored [m]
  int iterations_ = 100;
  float transformation_epsilon_ = 1e-6f;  ///< Stop when the squared update (rotation + translation) is below this
  float fitness_epsilon_ = 1e-6f;         ///< Stop when the mean squared pair distance changes less than this [m^2]
};

/** @brief Outcome of icpPointToPoint() */
struct IcpResult
{
  Eigen::Isometry3f transform_ = Eigen::Isometry3f::Identity();  ///< Applied to the source points (target frame)
  bool converged_ = false;
  int iterations_ = 0;
  size_t correspondences_ = 0;  ///< At the last iteration
  float fitness_ = 0.0f;        ///< Mean squared distance of every source point to its nearest target point, after the transform [m^2]
};

/**
 * @brief Rigid transform aligning the source points to the target (point-to-point, closed form per iteration)
 * @param guess Initial transform of the source points
 */
IcpResult icpPointToPoint(const std::vector<Eigen::Vector3f>& source, const KdTree3& target, const IcpConfig& config, const Eigen::Isometry3f& guess = Eigen::Isometry3f::Identity());

/** @brief Mean squared distance of the transformed source points to their nearest target point [m^2] */
float icpFitness(const std::vector<Eigen::Vector3f>& source, const KdTree3& target, const Eigen::Isometry3f& transform);

}  // namespace vineslam_core
