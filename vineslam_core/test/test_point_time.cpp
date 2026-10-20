#include <gtest/gtest.h>

#include <vineslam_core/algorithms/lidar_processing/point_time.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace vineslam_core
{
namespace
{

constexpr double kStamp = 1763386561.5;  // epoch seconds, as in greenhouse dataset
constexpr size_t kPoints = 100;

// Writes value at (point i, offset) of a raw buffer, optionally byte-swapped
template <typename T>
void put(std::vector<uint8_t>& buf, size_t point_step, size_t i, uint32_t offset, T value, bool swap = false)
{
  uint8_t bytes[sizeof(T)];
  std::memcpy(bytes, &value, sizeof(T));
  if (swap)
  {
    std::reverse(bytes, bytes + sizeof(T));
  }
  std::memcpy(buf.data() + i * point_step + offset, bytes, sizeof(T));
}

std::vector<double> resolve(const std::vector<uint8_t>& buf, size_t point_step, const std::vector<PointFieldInfo>& fields, bool big_endian = false)
{
  PointFieldInfo field;
  EXPECT_TRUE(selectPointTimeField(fields, "auto", field));
  std::vector<double> t;
  EXPECT_TRUE(readScalarField(buf.data(), buf.size(), kPoints, point_step, field, big_endian, t));
  toSecondsRelativeToStamp(t, PointTimeUnit::AUTO, PointTimeReference::AUTO, field.datatype, kStamp);
  return t;
}

TEST(PointTime, VelodyneFloatSecondsRelativeToScanEnd)
{
  // velodyne_pointcloud PointXYZIRT: x y z intensity (float32), ring (uint16) @16, time (float32) @18
  const size_t step = 22;
  std::vector<uint8_t> buf(kPoints * step, 0);
  for (size_t i = 0; i < kPoints; ++i)
  {
    put<float>(buf, step, i, 18, -0.1f + 0.1f * i / (kPoints - 1));
  }
  const auto t = resolve(buf, step, { { "x", 0, 7 }, { "y", 4, 7 }, { "z", 8, 7 }, { "intensity", 12, 7 }, { "ring", 16, 4 }, { "time", 18, 7 } });
  EXPECT_NEAR(t.front(), -0.1, 1e-6);
  EXPECT_NEAR(t.back(), 0.0, 1e-6);
}

TEST(PointTime, OusterUint32NanosecondsRelativeToScanStart)
{
  // ouster_ros PointOS: ... t (uint32, ns) @20
  const size_t step = 48;
  std::vector<uint8_t> buf(kPoints * step, 0);
  for (size_t i = 0; i < kPoints; ++i)
  {
    put<uint32_t>(buf, step, i, 20, static_cast<uint32_t>(1e6 * i));  // 0..99 ms
  }
  const auto t = resolve(buf, step, { { "x", 0, 7 }, { "y", 4, 7 }, { "z", 8, 7 }, { "intensity", 16, 7 }, { "t", 20, 6 }, { "ring", 26, 4 } });
  EXPECT_NEAR(t.front(), 0.0, 1e-9);
  EXPECT_NEAR(t.back(), 0.099, 1e-9);
}

TEST(PointTime, RobosenseFloat64AbsoluteSeconds)
{
  // rslidar_sdk PointXYZIRT: x y z intensity (float32), ring (uint16) @16, timestamp (float64) @18
  const size_t step = 26;
  std::vector<uint8_t> buf(kPoints * step, 0);
  for (size_t i = 0; i < kPoints; ++i)
  {
    put<double>(buf, step, i, 18, kStamp + 0.001 * i);
  }
  const auto t = resolve(buf, step, { { "x", 0, 7 }, { "y", 4, 7 }, { "z", 8, 7 }, { "intensity", 12, 7 }, { "ring", 16, 4 }, { "timestamp", 18, 8 } });
  EXPECT_NEAR(t.front(), 0.0, 1e-6);
  EXPECT_NEAR(t.back(), 0.099, 1e-6);
}

TEST(PointTime, LivoxOffsetTimeNanoseconds)
{
  const size_t step = 24;
  std::vector<uint8_t> buf(kPoints * step, 0);
  for (size_t i = 0; i < kPoints; ++i)
  {
    put<uint32_t>(buf, step, i, 16, static_cast<uint32_t>(5e5 * i));  // 0..49.5 ms
  }
  const auto t = resolve(buf, step, { { "x", 0, 7 }, { "y", 4, 7 }, { "z", 8, 7 }, { "intensity", 12, 7 }, { "offset_time", 16, 6 } });
  EXPECT_NEAR(t.back(), 0.0495, 1e-9);
}

TEST(PointTime, BigEndianBuffer)
{
  const size_t step = 16;
  std::vector<uint8_t> buf(kPoints * step, 0);
  for (size_t i = 0; i < kPoints; ++i)
  {
    put<float>(buf, step, i, 12, -0.05f, true);
  }
  const auto t = resolve(buf, step, { { "x", 0, 7 }, { "y", 4, 7 }, { "z", 8, 7 }, { "time", 12, 7 } }, true);
  EXPECT_NEAR(t[3], -0.05, 1e-6);
}

TEST(PointTime, ExplicitFieldAndUnit)
{
  const size_t step = 16;
  std::vector<uint8_t> buf(kPoints * step, 0);
  for (size_t i = 0; i < kPoints; ++i)
  {
    put<uint32_t>(buf, step, i, 12, 250u);  // microseconds
  }
  PointFieldInfo field;
  ASSERT_TRUE(selectPointTimeField({ { "x", 0, 7 }, { "stamp_us", 12, 6 } }, "stamp_us", field));
  std::vector<double> t;
  ASSERT_TRUE(readScalarField(buf.data(), buf.size(), kPoints, step, field, false, t));
  EXPECT_EQ(toSecondsRelativeToStamp(t, PointTimeUnit::MICROSECONDS, PointTimeReference::RELATIVE_TO_STAMP, field.datatype, kStamp), PointTimeReference::RELATIVE_TO_STAMP);
  EXPECT_NEAR(t[0], 250e-6, 1e-12);
}

TEST(PointTime, MissingFieldOrBadBuffer)
{
  PointFieldInfo field;
  EXPECT_FALSE(selectPointTimeField({ { "x", 0, 7 }, { "y", 4, 7 }, { "z", 8, 7 } }, "auto", field));
  EXPECT_FALSE(selectPointTimeField({ { "x", 0, 7 }, { "time", 12, 7 } }, "t", field));

  std::vector<uint8_t> buf(10, 0);
  std::vector<double> t;
  EXPECT_FALSE(readScalarField(buf.data(), buf.size(), 2, 16, { "time", 12, 7 }, false, t));  // buffer too small
  EXPECT_FALSE(readScalarField(buf.data(), buf.size(), 1, 8, { "time", 6, 7 }, false, t));    // field outside point
}

TEST(PointTime, AzimuthFallbackSpinningLidar)
{
  // VLP-16-like cloud in firing order: 1800 firings per revolution, clockwise, 16 rings per firing,
  // first firing at an arbitrary cut angle, stamp at the scan end
  const int firings = 1800, rings = 16;
  const double period = 0.1, start = 1.3;
  std::vector<Point> points;
  std::vector<double> truth;
  for (int f = 0; f < firings; ++f)
  {
    const double azimuth = start - 2.0 * M_PI * f / firings;  // clockwise: azimuth decreases
    for (int r = 0; r < rings; ++r)
    {
      const double elevation = (-15.0 + 2.0 * r) * M_PI / 180.0;
      points.emplace_back(10.0 * std::cos(elevation) * std::cos(azimuth), 10.0 * std::cos(elevation) * std::sin(azimuth), 10.0 * std::sin(elevation));
      truth.push_back((static_cast<double>(f) / firings - 1.0) * period);
    }
  }
  std::vector<double> t;
  estimatePointTimesFromAzimuth(points, points.size(), period, true, true, t);
  double max_err = 0.0;
  for (size_t i = 0; i < t.size(); ++i)
  {
    max_err = std::max(max_err, std::abs(t[i] - truth[i]));
  }
  EXPECT_LT(max_err, 1e-6);

  // Wrong rotation direction is detectable: times are mirrored
  estimatePointTimesFromAzimuth(points, points.size(), period, false, true, t);
  EXPECT_GT(std::abs(t[rings * 450] - truth[rings * 450]), 0.04);
}

TEST(PointTime, AzimuthFallbackStraddlingCutAngle)
{
  // The first firing group straddles the cut angle: its later points sit slightly "behind" the
  // first point and must stay at the start of the scan, not jump to the end
  std::vector<Point> points;
  for (int f = 0; f < 1000; ++f)
  {
    const double azimuth = -2.0 * M_PI * f / 1000.0;
    points.emplace_back(std::cos(azimuth), std::sin(azimuth), 0.0);
  }
  points.insert(points.begin() + 1, Point(std::cos(0.001), std::sin(0.001), 0.0));  // just "behind"
  std::vector<double> t;
  estimatePointTimesFromAzimuth(points, points.size(), 0.1, true, false, t);
  EXPECT_LT(std::abs(t[1]), 1e-3);
}

TEST(PointTime, AzimuthFallbackOrganizedRingMajorWithNaN)
{
  // velodyne_pointcloud organized layout: one row per ring, columns in firing order, NaN for no return
  const int firings = 900, rings = 16;
  const double period = 0.1, start = -2.0;
  std::vector<Point> points;
  std::vector<double> truth;
  for (int r = 0; r < rings; ++r)
  {
    for (int f = 0; f < firings; ++f)
    {
      const double azimuth = start - 2.0 * M_PI * f / firings;
      if ((r == 0 && f < 300) || (f % 97 == 5))
      {
        points.emplace_back(NAN, NAN, NAN);  // no return (including the very first point)
        truth.push_back(0.0);
        continue;
      }
      points.emplace_back(5.0 * std::cos(azimuth), 5.0 * std::sin(azimuth), -0.4);
      truth.push_back((static_cast<double>(f) / firings - 1.0) * period);
    }
  }
  std::vector<double> t;
  estimatePointTimesFromAzimuth(points, firings, period, true, true, t);
  double max_err = 0.0;
  for (size_t i = 0; i < t.size(); ++i)
  {
    if (std::isfinite(points[i].x_))
    {
      max_err = std::max(max_err, std::abs(t[i] - truth[i]));
    }
  }
  // the first third of the first revolution has no returns: the start is recovered from the
  // position of the first valid point
  EXPECT_LT(max_err, 1e-6);
}

}  // namespace
}  // namespace vineslam_core
