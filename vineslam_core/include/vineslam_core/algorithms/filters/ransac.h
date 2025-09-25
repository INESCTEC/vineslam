/**
 * @file ransac.h
 * @brief Implements RANSAC algorithm for plane fitting in 3D point clouds.
 */

#pragma once

#include <vector>
#include <iostream>
#include <cstdlib>
#include <Eigen/Dense>

#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/geometry/vec.h>
#include <vineslam_core/utils/constants.h>
// #include <vineslam_core/extern/thread_pool.h>

namespace vineslam_core
{

/**
 * @brief RANSAC-based plane fitting.
 *
 * Provides methods to estimate a plane or semi-plane from 3D points using
 * the RANSAC algorithm with optional PCA refinement of the normal vector.
 */
struct Ransac
{
  /**
   * @brief Estimate plane normal from inliers using PCA.
   * @param points Input points.
   * @param a Plane coefficient a.
   * @param b Plane coefficient b.
   * @param c Plane coefficient c.
   * @param d Plane coefficient d.
   */
  static void estimateNormal(const std::vector<Point>& points, float& a, float& b, float& c, float& d);

  /**
   * @brief Estimate a plane from 3D points using RANSAC.
   * @param in_pts Input points.
   * @param out_plane Output fitted plane.
   * @param max_iters Maximum RANSAC iterations.
   * @param dist_threshold Distance threshold for inliers.
   * @param filter_distant_pts If true, ignores points farther than 5m.
   * @return True if plane was found.
   */
  static bool process(const std::vector<Point>& in_pts, Plane& out_plane, int max_iters = 20, float dist_threshold = 0.08, bool filter_distant_pts = false);

  /**
   * @brief Estimate a semi-plane from 3D points using RANSAC.
   * @param in_pts Input points.
   * @param out_plane Output semi-plane.
   * @param max_iters Maximum RANSAC iterations.
   * @param dist_threshold Distance threshold for inliers.
   * @return True if semi-plane was found.
   */
  static bool process(const std::vector<Point>& in_pts, SemiPlane& out_plane, int max_iters = 20, float dist_threshold = 0.08);
};

}  // namespace vineslam_core
