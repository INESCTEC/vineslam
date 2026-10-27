/**
 * @file voxel_filter.h
 * @brief Voxel filter of the planar features (lidar.planar_source "less_flat")
 *
 * The less-flat planars of a scan are dense near the robot and sparse far from it (the ring
 * spacing grows with the range). Keeping one point per voxel removes mostly the near points, so
 * the features are both fewer and spread over the ranges, as the LeGO-LOAM down-sampled surface
 * cloud.
 */

#pragma once

#include <vineslam_core/data_structures/features/feature.h>

#include <cstddef>
#include <vector>

namespace vineslam_core
{

/**
 * @brief One planar per voxel: the measured point closest to the centroid of the voxel's points
 * @param planars Input features, any frame
 * @param voxel_size Voxel edge [m]; <= 0 returns the input unchanged
 * @param max_points Cap on the output (uniform subsampling of the voxels); 0 = no cap
 * @return Filtered features, in the order their voxels first appear in the input
 */
std::vector<Planar> voxelFilter(const std::vector<Planar>& planars, float voxel_size, size_t max_points = 0);

}  // namespace vineslam_core
