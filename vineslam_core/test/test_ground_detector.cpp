#include <gtest/gtest.h>

#include <vineslam_core/algorithms/lidar_processing/ground_detector.h>

#include <cmath>

namespace vineslam_core
{
namespace
{

constexpr int kRows = 16;
constexpr int kCols = 1800;
constexpr float kSensorHeight = 0.43f;  // VLP-16 height above the floor measured on greenhouse dataset
constexpr int kFlatCols = 60;

// VLP-16 ring elevation: -15 deg + 2 deg * row
float ringElevation(int row)
{
  return (-15.0f + 2.0f * row) * static_cast<float>(M_PI) / 180.0f;
}

Point floorPoint(int row, int col)
{
  const float dist = kSensorHeight / std::tan(-ringElevation(row));
  const float az = col * 0.2f * static_cast<float>(M_PI) / 180.0f;
  return Point(dist * std::cos(az), dist * std::sin(az), -kSensorHeight);
}

void setPoint(RangeImage& image, int row, int col, const Point& p)
{
  image.range_mat_(row, col) = p.norm3D();
  image.points_[col + row * kCols] = p;
}

// Flat floor seen by the 8 lowest rings in kFlatCols columns
RangeImage flatFloor()
{
  RangeImage image(kRows, kCols);
  for (int col = 0; col < kFlatCols; ++col)
  {
    for (int row = 0; row < 8; ++row)
    {
      setPoint(image, row, col, floorPoint(row, col));
    }
  }
  return image;
}

GroundDetectorConfig config()
{
  GroundDetectorConfig c;
  c.max_ground_points_ = 0;  // no downsampling: every accepted point is visible in the result
  return c;
}

bool contains(const std::vector<Point>& points, const Point& p)
{
  for (const auto& q : points)
  {
    if (q.distance(p) < 1e-4f)
    {
      return true;
    }
  }
  return false;
}

TEST(GroundDetector, AcceptsFlatFloor)
{
  GroundDetector detector(config());
  GroundDetectionResult result;
  ASSERT_TRUE(detector.detectGroundPlane(flatFloor(), result));
  EXPECT_TRUE(contains(result.raw_ground_points_, floorPoint(0, 10)));
  EXPECT_TRUE(contains(result.raw_ground_points_, floorPoint(7, 10)));
}

TEST(GroundDetector, RejectsDescendingPairAtObstacleEdge)
{
  // Lower ring hits the top edge of an obstacle 23 cm above the floor; the next ring passes over
  // it and hits the floor behind: the pair slopes down ~-13 deg. With the signed comparison
  // (v2 bug) this pair was accepted as flat ground.
  RangeImage image = flatFloor();
  const int col = kFlatCols + 5;
  const Point edge(2.0f, 0.0f, -0.20f);
  setPoint(image, 0, col, edge);
  setPoint(image, 1, col, Point(3.0f, 0.0f, -kSensorHeight));

  GroundDetector detector(config());
  GroundDetectionResult result;
  ASSERT_TRUE(detector.detectGroundPlane(image, result));
  EXPECT_FALSE(contains(result.raw_ground_points_, edge));
}

TEST(GroundDetector, HeightFilterDisabledByDefault)
{
  // Flat bench top 23 cm above the floor: flat, so accepted when the height filter is off
  RangeImage image = flatFloor();
  const int col = kFlatCols + 5;
  const Point bench_near(1.5f, 0.0f, -0.20f), bench_far(1.8f, 0.0f, -0.20f);
  setPoint(image, 0, col, bench_near);
  setPoint(image, 1, col, bench_far);

  GroundDetector detector(config());
  GroundDetectionResult result;
  ASSERT_TRUE(detector.detectGroundPlane(image, result));
  EXPECT_TRUE(contains(result.raw_ground_points_, bench_near));
}

TEST(GroundDetector, HeightFilterRejectsPointsCloseToSensorHeight)
{
  RangeImage image = flatFloor();
  const int col = kFlatCols + 5;
  const Point bench_near(1.5f, 0.0f, -0.20f), bench_far(1.8f, 0.0f, -0.20f);
  setPoint(image, 0, col, bench_near);
  setPoint(image, 1, col, bench_far);

  GroundDetectorConfig c = config();
  c.ground_height_threshold_ = kSensorHeight;  // ground must be > 0.215 m below the sensor
  GroundDetector detector(c);
  GroundDetectionResult result;
  ASSERT_TRUE(detector.detectGroundPlane(image, result));
  EXPECT_FALSE(contains(result.raw_ground_points_, bench_near));
  EXPECT_TRUE(contains(result.raw_ground_points_, floorPoint(0, 10)));
}

}  // namespace
}  // namespace vineslam_core
