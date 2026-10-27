#include <gtest/gtest.h>

#include <vineslam_core/algorithms/lidar_processing/voxel_filter.h>

#include <cmath>
#include <vector>

namespace vineslam_core
{
namespace
{

Planar planar(float x, float y, float z, int id = 0)
{
  return Planar(Point(x, y, z), 0, id);
}

TEST(VoxelFilter, OnePointPerVoxelClosestToTheCentroid)
{
  // Three points in the voxel [0, 0.2)^3 (centroid 0.1, 0.1, 0.1) and one in the next voxel in x
  const std::vector<Planar> in = { planar(0.01f, 0.01f, 0.01f, 1), planar(0.11f, 0.09f, 0.1f, 2), planar(0.18f, 0.2f - 1e-3f, 0.19f, 3), planar(0.25f, 0.1f, 0.1f, 4) };
  const std::vector<Planar> out = voxelFilter(in, 0.2f);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].id_, 2) << "the measured point closest to the centroid is kept, with its metadata";
  EXPECT_EQ(out[1].id_, 4);
}

TEST(VoxelFilter, NegativeCoordinatesAndNonFinitePoints)
{
  // -0.05 and +0.05 are in different voxels (floor), NaN is dropped
  const std::vector<Planar> in = { planar(-0.05f, 0.0f, 0.0f), planar(0.05f, 0.0f, 0.0f), planar(NAN, 0.0f, 0.0f) };
  EXPECT_EQ(voxelFilter(in, 0.2f).size(), 2u);
}

TEST(VoxelFilter, ThinsNearPointsMoreThanFarOnes)
{
  // Points on a wall with the angular spacing of a LiDAR: 1 deg apart at 2 m and at 20 m
  std::vector<Planar> in;
  for (float range : { 2.0f, 20.0f })
  {
    for (int i = 0; i < 30; ++i)
    {
      const float a = static_cast<float>(i) * static_cast<float>(M_PI) / 180.0f;
      in.push_back(planar(range * std::cos(a), range * std::sin(a), 0.1f, static_cast<int>(range)));
    }
  }
  const std::vector<Planar> out = voxelFilter(in, 0.2f);
  size_t near = 0, far = 0;
  for (const auto& p : out)
  {
    (p.id_ == 2 ? near : far)++;
  }
  EXPECT_LT(near, 30u / 2) << "35 mm spacing at 2 m: several points per voxel";
  EXPECT_EQ(far, 30u) << "350 mm spacing at 20 m: every point kept";
}

TEST(VoxelFilter, CapAndDisabled)
{
  std::vector<Planar> in;
  for (int i = 0; i < 100; ++i)
  {
    in.push_back(planar(static_cast<float>(i), 0.0f, 0.0f, i));
  }
  const std::vector<Planar> capped = voxelFilter(in, 0.2f, 10);
  ASSERT_EQ(capped.size(), 10u);
  EXPECT_EQ(capped.front().id_, 0);
  EXPECT_EQ(capped.back().id_, 90) << "uniform over the input";
  EXPECT_EQ(voxelFilter(in, 0.0f).size(), 100u);
  EXPECT_EQ(voxelFilter(in, 0.0f, 10).size(), 10u);
}

}  // namespace
}  // namespace vineslam_core
