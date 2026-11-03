#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/scan_to_map_optimizer.h>
#include <vineslam_core/algorithms/mapping/icp.h>
#include <vineslam_core/algorithms/mapping/keyframe_local_map.h>

#include <cmath>
#include <random>
#include <vector>

namespace vineslam_core
{
namespace
{

constexpr float DEG = static_cast<float>(M_PI) / 180.0f;

Eigen::Isometry3f pose(float x, float y, float z, float roll, float pitch, float yaw)
{
  Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
  T.linear() = (Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) * Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX())).toRotationMatrix();
  T.translation() = Eigen::Vector3f(x, y, z);
  return T;
}

TEST(KdTree3, KnnMatchesBruteForce)
{
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> u(-10.0f, 10.0f);
  std::vector<Eigen::Vector3f> pts(3000);
  for (auto& p : pts)
  {
    p = Eigen::Vector3f(u(rng), u(rng), 0.2f * u(rng));
  }
  KdTree3 tree;
  tree.build(pts);
  std::vector<size_t> idx;
  std::vector<float> sq;
  for (int q = 0; q < 200; ++q)
  {
    const Eigen::Vector3f query(u(rng), u(rng), u(rng));
    ASSERT_EQ(tree.knn(query, 5, idx, sq), 5u);
    std::vector<float> all;
    for (const auto& p : pts)
    {
      all.push_back((p - query).squaredNorm());
    }
    std::sort(all.begin(), all.end());
    for (size_t k = 0; k < 5; ++k)
    {
      EXPECT_FLOAT_EQ(sq[k], all[k]);
      EXPECT_FLOAT_EQ((pts[idx[k]] - query).squaredNorm(), sq[k]);
    }
  }
}

TEST(VoxelCentroids, CentroidPerVoxel)
{
  const std::vector<Eigen::Vector3f> pts = { { 0.05f, 0.05f, 0.05f }, { 0.15f, 0.15f, 0.15f }, { -0.05f, 0.0f, 0.0f }, { 0.35f, 0.0f, 0.0f } };
  const std::vector<Eigen::Vector3f> out = voxelCentroids(pts, 0.2f);
  ASSERT_EQ(out.size(), 3u);
  // Ordered by voxel index: x = -1, 0, 1
  EXPECT_NEAR(out[0].x(), -0.05f, 1e-6f);
  EXPECT_NEAR(out[1].x(), 0.1f, 1e-6f);
  EXPECT_NEAR(out[1].z(), 0.1f, 1e-6f);
  EXPECT_NEAR(out[2].x(), 0.35f, 1e-6f);
}

// A box-like scene: floor, two walls, an end wall and vertical posts (corners), sampled densely
void scene(std::vector<Eigen::Vector3f>& surfaces, std::vector<Eigen::Vector3f>& corners, bool with_end_wall)
{
  surfaces.clear();
  corners.clear();
  for (float x = -10.0f; x <= 10.0f; x += 0.1f)
  {
    for (float y = -3.0f; y <= 3.0f; y += 0.1f)
    {
      surfaces.emplace_back(x, y, -1.0f);  // floor
    }
    for (float z = -1.0f; z <= 1.5f; z += 0.1f)
    {
      surfaces.emplace_back(x, -3.0f, z);  // walls
      surfaces.emplace_back(x, 3.0f + 0.05f * x, z);
    }
  }
  if (with_end_wall)
  {
    for (float y = -3.0f; y <= 3.0f; y += 0.1f)
    {
      for (float z = -1.0f; z <= 1.5f; z += 0.1f)
      {
        surfaces.emplace_back(10.0f, y, z);
      }
    }
    for (float px : { -6.0f, -2.0f, 3.0f, 7.0f })
    {
      for (float z = -1.0f; z <= 1.5f; z += 0.05f)
      {
        corners.emplace_back(px, -2.5f, z);
        corners.emplace_back(px + 0.5f, 2.4f, z);
      }
    }
  }
}

void toRobot(const std::vector<Eigen::Vector3f>& map_points, const Eigen::Isometry3f& truth, size_t step, std::vector<Eigen::Vector3f>& out)
{
  out.clear();
  const Eigen::Isometry3f inv = truth.inverse();
  for (size_t i = 0; i < map_points.size(); i += step)
  {
    out.push_back(inv * map_points[i]);
  }
}

TEST(ScanToMapTest, RecoversAPerturbedPose)
{
  std::vector<Eigen::Vector3f> surfaces, corners;
  scene(surfaces, corners, true);
  KdTree3 surface_map, corner_map;
  surface_map.build(voxelCentroids(surfaces, 0.2f));
  corner_map.build(corners);

  const Eigen::Isometry3f truth = pose(1.0f, 0.5f, 0.1f, 1.0f * DEG, -0.5f * DEG, 20.0f * DEG);
  std::vector<Eigen::Vector3f> scan_s, scan_c;
  toRobot(surfaces, truth, 7, scan_s);
  toRobot(corners, truth, 2, scan_c);

  ScanToMapConfig config;
  const ScanToMapOptimizer optimizer(config);
  const Eigen::Isometry3f guess = truth * pose(0.15f, -0.1f, 0.05f, -0.5f * DEG, 0.5f * DEG, 2.0f * DEG);
  const ScanToMapResult r = optimizer.optimize(scan_c, scan_s, guess, corner_map, surface_map);
  ASSERT_TRUE(r.optimised_);
  EXPECT_FALSE(r.degenerate_);
  EXPECT_GT(r.surface_correspondences_, 100u);
  const Eigen::Isometry3f err = truth.inverse() * r.pose_;
  EXPECT_LT(err.translation().norm(), 0.01f);
  EXPECT_LT(Eigen::AngleAxisf(err.linear()).angle(), 0.1f * DEG);
}

// Localization confidence signals: residuals after the registration, and the overlap with the map
TEST(ScanToMapTest, ResidualsAndOverlap)
{
  std::vector<Eigen::Vector3f> surfaces, corners;
  scene(surfaces, corners, true);
  KdTree3 surface_map, corner_map;
  surface_map.build(voxelCentroids(surfaces, 0.2f));
  corner_map.build(corners);
  const Eigen::Isometry3f truth = pose(1.0f, 0.5f, 0.1f, 1.0f * DEG, -0.5f * DEG, 20.0f * DEG);
  std::vector<Eigen::Vector3f> scan_s, scan_c;
  toRobot(surfaces, truth, 7, scan_s);
  toRobot(corners, truth, 2, scan_c);
  const ScanToMapOptimizer optimizer;
  const Eigen::Isometry3f guess = truth * pose(0.15f, -0.1f, 0.05f, -0.5f * DEG, 0.5f * DEG, 2.0f * DEG);

  const ScanToMapResult r = optimizer.optimize(scan_c, scan_s, guess, corner_map, surface_map);
  ASSERT_TRUE(r.optimised_);
  EXPECT_EQ(r.scan_corners_, scan_c.size());
  EXPECT_EQ(r.scan_surfaces_, scan_s.size());
  EXPECT_GT(r.surface_correspondences_, scan_s.size() * 8 / 10);
  EXPECT_LT(r.surface_residual_, 0.02f);
  EXPECT_LT(r.corner_residual_, 0.05f);

  // Half of the scan far from the map (a place the map does not cover): about half the overlap
  std::vector<Eigen::Vector3f> half = scan_s;
  for (size_t i = 0; i < half.size(); i += 2)
  {
    half[i] += Eigen::Vector3f(100.0f, 0.0f, 0.0f);
  }
  const ScanToMapResult h = optimizer.optimize(scan_c, half, guess, corner_map, surface_map);
  ASSERT_TRUE(h.optimised_);
  EXPECT_LT(h.surface_correspondences_, r.surface_correspondences_ * 6 / 10);
  EXPECT_GT(h.surface_correspondences_, r.surface_correspondences_ * 4 / 10);

  // Not registered (the guess, no iterations to move it): residuals above the registered ones
  ScanToMapConfig one;
  one.iterations_ = 1;
  const ScanToMapResult g = ScanToMapOptimizer(one).optimize(scan_c, scan_s, guess, corner_map, surface_map);
  EXPECT_GT(g.surface_residual_, 3.0f * r.surface_residual_);
}

TEST(ScanToMap, CorridorAlongXIsNotFlagged)
{
  // Walls and floor only: x is not observable
  std::vector<Eigen::Vector3f> surfaces, corners;
  for (float x = -10.0f; x <= 10.0f; x += 0.1f)
  {
    for (float y = -3.0f; y <= 3.0f; y += 0.1f)
    {
      surfaces.emplace_back(x, y, -1.0f);  // floor
    }
    for (float z = -1.0f; z <= 1.5f; z += 0.1f)
    {
      surfaces.emplace_back(x, -3.0f, z);  // parallel walls
      surfaces.emplace_back(x, 3.0f, z);
    }
  }
  KdTree3 surface_map, corner_map;
  surface_map.build(voxelCentroids(surfaces, 0.2f));
  std::vector<Eigen::Vector3f> fake_corners(20, Eigen::Vector3f(100.0f, 100.0f, 100.0f));  // far away: never matched
  corner_map.build(fake_corners);

  const Eigen::Isometry3f truth = pose(0.0f, 0.2f, 0.0f, 0.0f, 0.0f, 3.0f * DEG);
  std::vector<Eigen::Vector3f> scan_s, scan_c;
  toRobot(surfaces, truth, 5, scan_s);
  const Eigen::Isometry3f guess = truth * pose(0.3f, 0.1f, 0.0f, 0.0f, 0.0f, 1.0f * DEG);
  ScanToMapConfig config;
  config.degeneracy_eigen_threshold_ = 1e3f;  // dense synthetic scan: well-observed directions are >> 1e3
  const ScanToMapResult r = ScanToMapOptimizer(config).optimize(scan_c, scan_s, guess, corner_map, surface_map);
  ASSERT_TRUE(r.optimised_);
  // The degeneracy test of the reference implementation starts from the largest eigenvalue (see
  // scan_to_map_optimizer.h): the corridor is not flagged, even with a threshold above its weak direction
  EXPECT_FALSE(r.degenerate_);
  const Eigen::Vector3f err = r.pose_.translation() - truth.translation();
  EXPECT_NEAR(err.y(), 0.0f, 0.01f);
  EXPECT_NEAR(err.z(), 0.0f, 0.01f);
}

// Floor and boxes at random places (no symmetry), as the history submap of a loop closure
std::vector<Eigen::Vector3f> clutteredScene()
{
  std::mt19937 rng(11);
  std::uniform_real_distribution<float> u(-15.0f, 15.0f), size(0.5f, 2.0f);
  std::vector<Eigen::Vector3f> points;
  for (float x = -15.0f; x <= 15.0f; x += 0.3f)
  {
    for (float y = -15.0f; y <= 15.0f; y += 0.3f)
    {
      points.emplace_back(x, y, -1.0f);
    }
  }
  for (int b = 0; b < 25; ++b)
  {
    const float cx = u(rng), cy = u(rng), sx = size(rng), sy = size(rng), h = size(rng);
    for (float z = -1.0f; z <= -1.0f + h; z += 0.1f)
    {
      for (float t = 0.0f; t <= 1.0f; t += 0.05f)
      {
        points.emplace_back(cx - sx / 2 + t * sx, cy - sy / 2, z);
        points.emplace_back(cx - sx / 2 + t * sx, cy + sy / 2, z);
        points.emplace_back(cx - sx / 2, cy - sy / 2 + t * sy, z);
        points.emplace_back(cx + sx / 2, cy - sy / 2 + t * sy, z);
      }
    }
  }
  return points;
}

TEST(Icp, RecoversMetresOfDrift)
{
  // Loop closure case: the latest keyframe's scan (points within 10 m of the robot) lies inside the
  // history submap but is off by 1.5 m / 0.5 m / 5 deg
  const std::vector<Eigen::Vector3f> target_points = voxelCentroids(clutteredScene(), 0.2f);
  KdTree3 target;
  target.build(target_points);
  const Eigen::Isometry3f offset = pose(1.5f, 0.5f, 0.0f, 0.0f, 0.0f, 5.0f * DEG);
  std::vector<Eigen::Vector3f> source;
  for (size_t i = 0; i < target_points.size(); i += 2)
  {
    if (target_points[i].head<2>().norm() < 10.0f)
    {
      source.push_back(offset.inverse() * target_points[i]);
    }
  }
  const IcpResult r = icpPointToPoint(source, target, IcpConfig());
  EXPECT_TRUE(r.converged_);
  const Eigen::Isometry3f err = offset.inverse() * r.transform_;
  EXPECT_LT(err.translation().norm(), 0.05f);
  EXPECT_LT(Eigen::AngleAxisf(err.linear()).angle(), 0.3f * DEG);
  EXPECT_LT(r.fitness_, 0.01f) << "loops are accepted below 0.3";
  EXPECT_GT(icpFitness(source, target, Eigen::Isometry3f::Identity()), 0.05f) << "before the alignment";
}

TEST(KeyframeLocalMap, KeepsTheLatestKeyframes)
{
  KeyframeLocalMapConfig config;
  config.keyframes_ = 2;
  KeyframeLocalMap map(config);
  for (int k = 0; k < 3; ++k)
  {
    map.addKeyframe(pose(static_cast<float>(k), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f), { Eigen::Vector3f(0.0f, 0.0f, 0.0f) }, { Eigen::Vector3f(0.0f, 1.0f, 0.0f) });
  }
  map.build();
  EXPECT_EQ(map.keyframes(), 2u);
  ASSERT_EQ(map.corners().size(), 2u);
  EXPECT_NEAR(map.corners().points()[0].x(), 1.0f, 1e-6f) << "the first keyframe was dropped";
  EXPECT_NEAR(map.surfaces().points()[1].y(), 1.0f, 1e-6f);
}

}  // namespace
}  // namespace vineslam_core
