#include <gtest/gtest.h>

#include <vineslam_core/algorithms/lidar_processing/range_projector.h>
#include <vineslam_core/algorithms/lidar_processing/ring_geometry.h>

#include <cmath>
#include <vector>

namespace vineslam_core
{
namespace
{

constexpr float DEG = static_cast<float>(M_PI) / 180.0f;

// Rings fired out of elevation order, as the Robosense of the vineyard dataset B bags
const std::vector<float> RING_ELEVATIONS_DEG = { 2.6f, 0.0f, 5.4f, -12.8f, -2.6f, -27.6f, -9.9f, -1.3f };

void makeScan(std::vector<Point>& points, std::vector<int>& rings, int columns = 360)
{
  points.clear();
  rings.clear();
  for (size_t ring = 0; ring < RING_ELEVATIONS_DEG.size(); ++ring)
  {
    const float el = RING_ELEVATIONS_DEG[ring] * DEG;
    for (int c = 0; c < columns; ++c)
    {
      const float az = static_cast<float>(c) * 2.0f * static_cast<float>(M_PI) / static_cast<float>(columns);  // column centres
      const float range = 10.0f;
      points.emplace_back(range * std::cos(el) * std::cos(az), range * std::cos(el) * std::sin(az), range * std::sin(el));
      rings.push_back(static_cast<int>(ring));
    }
  }
}

TEST(RingSource, Resolve)
{
  bool ok = false;
  EXPECT_EQ(resolveRingSource("auto", true, 1, ok), RingSource::FIELD);
  EXPECT_TRUE(ok);
  EXPECT_EQ(resolveRingSource("auto", false, 32, ok), RingSource::ORGANIZED);
  EXPECT_EQ(resolveRingSource("auto", false, 1, ok), RingSource::ELEVATION);
  EXPECT_TRUE(ok);
  EXPECT_EQ(resolveRingSource("field", false, 32, ok), RingSource::ELEVATION);
  EXPECT_FALSE(ok);
  EXPECT_EQ(resolveRingSource("organized", false, 1, ok), RingSource::ELEVATION);
  EXPECT_FALSE(ok);
  EXPECT_EQ(resolveRingSource("organized", true, 16, ok), RingSource::ORGANIZED);
  EXPECT_TRUE(ok);
  EXPECT_EQ(resolveRingSource("elevation", true, 16, ok), RingSource::ELEVATION);
  EXPECT_TRUE(ok);
  EXPECT_EQ(resolveRingSource("bogus", true, 16, ok), RingSource::ELEVATION);
  EXPECT_FALSE(ok);
}

TEST(RingCalibrator, OrdersRingsByElevation)
{
  RingCalibrator calibrator(3);
  std::vector<Point> points;
  std::vector<int> rings;
  makeScan(points, rings);
  for (int s = 0; s < 3; ++s)
  {
    EXPECT_FALSE(calibrator.ready());
    calibrator.add(points, rings);
  }
  ASSERT_TRUE(calibrator.ready());
  const RingGeometry g = calibrator.geometry(-2.0f * DEG);
  ASSERT_EQ(g.rings_, 8);
  // Expected order from the bottom: rings 5 (-27.6), 3 (-12.8), 6 (-9.9), 4 (-2.6), 7 (-1.3), 1 (0), 0 (2.6), 2 (5.4)
  const std::vector<int> expected_row = { 6, 5, 7, 1, 3, 0, 2, 4 };
  EXPECT_EQ(g.ring_to_row_, expected_row);
  for (size_t r = 1; r < g.elevations_.size(); ++r)
  {
    EXPECT_LT(g.elevations_[r - 1], g.elevations_[r]);
  }
  EXPECT_NEAR(g.elevations_.front(), -27.6f * DEG, 0.05f * DEG);
  EXPECT_EQ(g.ground_rows_, 4);  // below -2 deg: -27.6, -12.8, -9.9, -2.6
  EXPECT_NEAR(g.ang_res_y_, (5.4f + 27.6f) / 7.0f * DEG, 0.05f * DEG);
}

TEST(RangeProjector, RowsFromRings)
{
  std::vector<Point> points;
  std::vector<int> rings;
  makeScan(points, rings);
  RingCalibrator calibrator(1);
  calibrator.add(points, rings);
  const RingGeometry g = calibrator.geometry(-2.0f * DEG);

  RangeProjectorConfig config;
  config.vertical_scans_ = g.rings_;
  config.horizontal_scans_ = 360;
  config.ang_res_x_ = 1.0f * DEG;
  config.ring_to_row_ = g.ring_to_row_;
  config.robot_dim_x_ = config.robot_dim_y_ = 0.0f;
  RangeProjector projector(config);
  RangeImage image(config.vertical_scans_, config.horizontal_scans_);
  ASSERT_TRUE(projector.projectToRangeImage(points, rings, image));
  // Every point lands in its own cell: one per ring and column
  EXPECT_EQ(image.valid_points_count_, static_cast<int>(points.size()));
  // Row of each ring is its elevation rank: the stored point of a row has that row's elevation
  for (int row = 0; row < g.rings_; ++row)
  {
    const Point& p = image.getPoint(row, 10);
    const float el = std::atan2(p.z_, std::hypot(p.x_, p.y_));
    EXPECT_NEAR(el, g.elevations_[row], 0.01f * DEG) << "row " << row;
    EXPECT_FLOAT_EQ(p.intensity_, static_cast<float>(row));
  }
}

TEST(RangeProjector, ElevationModeUnchangedWithoutRingGeometry)
{
  // VLP-16 like rings: without ring_to_row_ the rings are ignored and rows come from the elevation
  std::vector<Point> points;
  std::vector<int> rings;
  for (int ring = 0; ring < 16; ++ring)
  {
    const float el = (-15.0f + 2.0f * static_cast<float>(ring)) * DEG;
    for (int c = 0; c < 100; ++c)
    {
      const float az = static_cast<float>(c) * 3.6f * DEG + 0.1f * DEG;
      points.emplace_back(8.0f * std::cos(el) * std::cos(az), 8.0f * std::cos(el) * std::sin(az), 8.0f * std::sin(el));
      rings.push_back(15 - ring);  // deliberately reversed: must not matter
    }
  }
  RangeProjectorConfig config;
  config.vertical_scans_ = 16;
  config.horizontal_scans_ = 1800;
  config.vertical_angle_bottom_ = (15.0f + 0.1f) * DEG;
  config.ang_res_x_ = 0.2f * DEG;
  config.ang_res_y_ = 2.0f * DEG;
  RangeProjector projector(config);
  RangeImage with_rings(16, 1800), without(16, 1800);
  ASSERT_TRUE(projector.projectToRangeImage(points, rings, with_rings));
  ASSERT_TRUE(projector.projectToRangeImage(points, without));
  EXPECT_EQ(with_rings.valid_points_count_, without.valid_points_count_);
  EXPECT_TRUE(with_rings.range_mat_.isApprox(without.range_mat_));
}

TEST(OrganizedLayout, DetectedFromTheData)
{
  // 8 rings x 360 columns, stored ring-fastest (Robosense / Velodyne) and ring-slowest (Ouster)
  std::vector<Point> points;
  std::vector<int> rings;
  makeScan(points, rings);  // ring-slowest order: ring after ring
  std::vector<Point> fastest(points.size());
  const size_t columns = 360;
  for (size_t ring = 0; ring < 8; ++ring)
  {
    for (size_t c = 0; c < columns; ++c)
    {
      fastest[c * 8 + ring] = points[ring * columns + c];
    }
  }
  float slow = 0.0f, fast = 0.0f;
  EXPECT_EQ(detectOrganizedLayout(points, 8, slow, fast), OrganizedLayout::RING_SLOWEST);
  EXPECT_LT(slow, 0.01f * DEG);
  EXPECT_EQ(detectOrganizedLayout(fastest, 8, slow, fast), OrganizedLayout::RING_FASTEST);
  EXPECT_LT(fast, 0.01f * DEG);
  EXPECT_EQ(organizedRing(8 * 5 + 3, fastest.size(), 8, OrganizedLayout::RING_FASTEST), 3);
  EXPECT_EQ(organizedRing(360 * 5 + 3, points.size(), 8, OrganizedLayout::RING_SLOWEST), 5);
}

}  // namespace
}  // namespace vineslam_core
