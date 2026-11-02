#include <gtest/gtest.h>

#include <vineslam_core/algorithms/lidar_processing/lidar_processor.h>

#include <cmath>
#include <random>
#include <vector>

namespace vineslam_core
{
namespace
{

constexpr float DEG = static_cast<float>(M_PI) / 180.0f;

// VLP-16-like scan 1 m above the ground between two walls 2 m away, with a patch of
// vegetation-like clutter (scattered ranges: small rejected segments) above the ground rows
std::vector<Point> syntheticScan()
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> clutter(4.0f, 9.0f);
  std::vector<Point> cloud;
  for (int ring = 0; ring < 16; ++ring)
  {
    const float el = (-15.0f + 2.0f * static_cast<float>(ring)) * DEG;
    for (int c = 0; c < 1800; ++c)
    {
      const float az = (static_cast<float>(c) + 0.5f) * 0.2f * DEG - static_cast<float>(M_PI);
      const float dx = std::cos(el) * std::cos(az), dy = std::cos(el) * std::sin(az), dz = std::sin(el);
      float range = 50.0f;
      if (dz < 0.0f)
      {
        range = std::min(range, -1.0f / dz);  // ground
      }
      if (std::abs(dy) > 1e-6f)
      {
        range = std::min(range, 2.0f / std::abs(dy));  // walls at y = +-2
      }
      const bool in_patch = az > 1.2f && az < 1.9f && ring >= 9;
      if (in_patch)
      {
        range = clutter(rng);
      }
      if (range < 50.0f)
      {
        cloud.emplace_back(range * dx, range * dy, range * dz);
      }
    }
  }
  return cloud;
}

TEST(DenseFeatureSets, OffByDefault)
{
  auto processor = createLidarProcessor("Velodyne");
  ASSERT_TRUE(processor);
  std::vector<Corner> corners;
  std::vector<Planar> planars, less_flat;
  SemiPlane ground;
  DenseFeatureSets dense;
  ASSERT_TRUE(processor->extractFeatures(syntheticScan(), {}, corners, planars, less_flat, ground, &dense));
  EXPECT_TRUE(dense.less_sharp_.empty());
  EXPECT_TRUE(dense.outliers_.empty());
}

TEST(DenseFeatureSets, LessSharpAndOutliers)
{
  const std::vector<Point> scan = syntheticScan();
  auto v2 = createLidarProcessor("Velodyne");
  auto with_dense = createLidarProcessor("Velodyne");
  with_dense->setDenseSets(true);
  std::vector<Corner> corners_v2, corners;
  std::vector<Planar> planars, less_flat;
  SemiPlane ground;
  DenseFeatureSets none, dense;
  ASSERT_TRUE(v2->extractFeatures(scan, {}, corners_v2, planars, less_flat, ground, &none));
  ASSERT_TRUE(with_dense->extractFeatures(scan, {}, corners, planars, less_flat, ground, &dense));

  // Less sharp: at most 20 per sub-region (16 rings x 6), a superset of the corners
  EXPECT_EQ(corners.size(), corners_v2.size()) << "the sharp edges are picked first, as in v2";
  EXPECT_GT(dense.less_sharp_.size(), corners.size());
  EXPECT_LE(dense.less_sharp_.size(), 20u * 6u * 16u);
  for (const auto& c : corners)
  {
    bool found = false;
    for (const auto& l : dense.less_sharp_)
    {
      found |= l.id_ == c.id_ && l.pos_.x_ == c.pos_.x_ && l.pos_.y_ == c.pos_.y_ && l.pos_.z_ == c.pos_.z_;
    }
    EXPECT_TRUE(found) << "corner " << c.id_ << " not in the less sharp";
  }
  // Dense less flat: ground included (every 5th column of the ground rows); the filter's
  // less flat without the ground-mask points
  size_t ground_in_dense = 0, ground_in_filter = 0;
  for (const auto& p : dense.less_flat_)
  {
    ground_in_dense += p.pos_.z_ < -0.9f ? 1 : 0;
  }
  for (const auto& p : less_flat)
  {
    ground_in_filter += p.pos_.z_ < -0.9f ? 1 : 0;
  }
  // (the walls hide most of the ground here; low points outside the ground mask stay in both)
  EXPECT_GT(ground_in_dense, 100u);
  EXPECT_GT(ground_in_dense, 2 * ground_in_filter) << "the ground mask points are in the dense less flat only";
  EXPECT_GT(dense.less_flat_.size(), less_flat.size());

  // Outliers: rejected segments above the ground rows (rows > 7, i.e.
  // elevation >= +1 deg on the VLP-16), every 5th column; mostly the clutter patch
  ASSERT_FALSE(dense.outliers_.empty());
  EXPECT_LT(dense.outliers_.size(), 8u * 1800u / 5u);
  size_t in_patch = 0;
  for (const auto& p : dense.outliers_)
  {
    const float az = std::atan2(p.y_, p.x_);
    const float el = std::atan2(p.z_, std::hypot(p.x_, p.y_));
    EXPECT_GT(el, 0.5f * DEG) << "outlier in a ground row";
    in_patch += (az > 1.15f && az < 1.95f) ? 1 : 0;
  }
  EXPECT_GT(in_patch, dense.outliers_.size() / 2);
}

}  // namespace
}  // namespace vineslam_core
