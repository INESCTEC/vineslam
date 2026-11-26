#include <gtest/gtest.h>

#include <vineslam_core/algorithms/lidar_processing/deskewer.h>

#include <cmath>
#include <functional>
#include <vector>

namespace vineslam_core
{
namespace
{

constexpr double kStamp = 1000.0;  // scan stamp = scan end, points in [-0.1, 0] s
constexpr int kPoints = 2000;

using PoseFn = std::function<Eigen::Isometry3d(double)>;  // T_W_B at a time relative to the stamp

// Wall at x = 10 (sensor frame at the stamp spans y in [-5, 5], z = 0) plus a few points behind
std::vector<Eigen::Vector3d> worldPoints(const Eigen::Isometry3d& world_to_sensor_at_stamp)
{
  std::vector<Eigen::Vector3d> pts;
  for (int i = 0; i < kPoints; ++i)
  {
    const double s = static_cast<double>(i) / (kPoints - 1);
    const Eigen::Vector3d in_sensor = (i % 4 == 0) ? Eigen::Vector3d(-8.0, 6.0 * s - 3.0, 1.0) : Eigen::Vector3d(10.0, 10.0 * s - 5.0, 0.0);
    pts.push_back(world_to_sensor_at_stamp.inverse() * in_sensor);
  }
  return pts;
}

struct Scan
{
  std::vector<Point> measured;
  std::vector<double> times;
  std::vector<Eigen::Vector3d> expected;  // in the sensor frame at the stamp
};

Scan simulate(const PoseFn& body_pose, const Eigen::Isometry3d& base_to_sensor)
{
  const Eigen::Isometry3d sensor_at_stamp = body_pose(0.0) * base_to_sensor;
  const auto world = worldPoints(sensor_at_stamp.inverse());
  Scan scan;
  for (int i = 0; i < kPoints; ++i)
  {
    const double t = -0.1 + 0.1 * i / (kPoints - 1);
    const Eigen::Vector3d p = (body_pose(t) * base_to_sensor).inverse() * world[i];
    scan.measured.emplace_back(p.x(), p.y(), p.z());
    scan.times.push_back(t);
    scan.expected.push_back(sensor_at_stamp.inverse() * world[i]);
  }
  return scan;
}

double maxError(const Scan& scan)
{
  double err = 0.0;
  for (size_t i = 0; i < scan.measured.size(); ++i)
  {
    const Point& p = scan.measured[i];
    err = std::max(err, (Eigen::Vector3d(p.x_, p.y_, p.z_) - scan.expected[i]).norm());
  }
  return err;
}

void addConstant(Deskewer& d, const Eigen::Vector3d& w, const Eigen::Vector3d& v, bool rotation = true, bool translation = true)
{
  for (double t = -0.2; t <= 0.05; t += 0.05)
  {
    if (rotation)
    {
      d.addAngularVelocity(kStamp + t, w);
    }
    if (translation)
    {
      d.addLinearVelocity(kStamp + t, v);
    }
  }
}

TEST(Deskewer, PureRotationStraightensWall)
{
  const double w = 0.5;  // rad/s, a fast turn
  Scan scan = simulate([&](double t) { return Eigen::Isometry3d(Eigen::AngleAxisd(w * t, Eigen::Vector3d::UnitZ())); }, Eigen::Isometry3d::Identity());
  const double before = maxError(scan);
  EXPECT_GT(before, 0.4);  // ~2.9 deg at 10 m: what the v2 maps get in turns

  Deskewer deskewer;
  addConstant(deskewer, Eigen::Vector3d(0, 0, w), Eigen::Vector3d::Zero(), true, false);
  EXPECT_EQ(deskewer.deskew(scan.measured, scan.times, kStamp), DeskewSource::ROTATION);
  EXPECT_LT(maxError(scan), 5e-3);  // nearest 1 ms table node: <= 0.5 ms * 0.5 rad/s * 10 m
}

TEST(Deskewer, PureTranslation)
{
  const double v = 1.0;
  Scan scan = simulate([&](double t) { return Eigen::Isometry3d(Eigen::Translation3d(v * t, 0, 0)); }, Eigen::Isometry3d::Identity());
  Deskewer deskewer;
  addConstant(deskewer, Eigen::Vector3d::Zero(), Eigen::Vector3d(v, 0, 0), false, true);
  EXPECT_EQ(deskewer.deskew(scan.measured, scan.times, kStamp), DeskewSource::TRANSLATION);
  EXPECT_LT(maxError(scan), 1e-3);
}

TEST(Deskewer, ArcRotationAndTranslation)
{
  const double w = 0.4, v = 0.8;  // driving along a curve
  auto pose = [&](double t) {
    Eigen::Isometry3d T(Eigen::AngleAxisd(w * t, Eigen::Vector3d::UnitZ()));
    T.translation() = Eigen::Vector3d(v / w * std::sin(w * t), v / w * (1.0 - std::cos(w * t)), 0.0);
    return T;
  };
  Scan scan = simulate(pose, Eigen::Isometry3d::Identity());
  Deskewer deskewer;
  addConstant(deskewer, Eigen::Vector3d(0, 0, w), Eigen::Vector3d(v, 0, 0));
  EXPECT_EQ(deskewer.deskew(scan.measured, scan.times, kStamp), DeskewSource::ROTATION_AND_TRANSLATION);
  EXPECT_LT(maxError(scan), 5e-3);
}

TEST(Deskewer, LeverArmOfMountedSensor)
{
  // Sensor 0.9 m above base_link, 0.2 m forward, yawed 30 deg; the robot rolls at 0.5 rad/s:
  // the sensor also translates because of the lever arm
  Eigen::Isometry3d base_to_sensor(Eigen::AngleAxisd(M_PI / 6, Eigen::Vector3d::UnitZ()));
  base_to_sensor.translation() = Eigen::Vector3d(0.2, 0.0, 0.9);
  const double w = 0.5;
  Scan scan = simulate([&](double t) { return Eigen::Isometry3d(Eigen::AngleAxisd(w * t, Eigen::Vector3d::UnitX())); }, base_to_sensor);

  Deskewer deskewer;
  deskewer.setBaseToSensor(base_to_sensor);
  addConstant(deskewer, Eigen::Vector3d(w, 0, 0), Eigen::Vector3d::Zero(), true, false);
  deskewer.deskew(scan.measured, scan.times, kStamp);
  EXPECT_LT(maxError(scan), 5e-3);
}

TEST(Deskewer, TimeVaryingAngularVelocity)
{
  // Yaw rate ramping 0 -> 0.6 rad/s during the scan (sampled every 10 ms, linear interpolation)
  const double a = 0.6, b = 6.0;  // w(t) = a + b t, t in [-0.1, 0]
  auto yaw = [&](double t) { return a * t + 0.5 * b * t * t; };
  Scan scan = simulate([&](double t) { return Eigen::Isometry3d(Eigen::AngleAxisd(yaw(t), Eigen::Vector3d::UnitZ())); }, Eigen::Isometry3d::Identity());
  Deskewer deskewer;
  for (double t = -0.15; t <= 0.05; t += 0.01)
  {
    deskewer.addAngularVelocity(kStamp + t, Eigen::Vector3d(0, 0, a + b * t));
  }
  deskewer.deskew(scan.measured, scan.times, kStamp);
  EXPECT_LT(maxError(scan), 5e-3);
}

TEST(Deskewer, NoSamplesLeavesPointsUnchanged)
{
  Scan scan = simulate([](double t) { return Eigen::Isometry3d(Eigen::AngleAxisd(0.5 * t, Eigen::Vector3d::UnitZ())); }, Eigen::Isometry3d::Identity());
  const auto original = scan.measured;
  Deskewer deskewer;
  EXPECT_EQ(deskewer.deskew(scan.measured, scan.times, kStamp), DeskewSource::NONE);
  for (size_t i = 0; i < original.size(); ++i)
  {
    EXPECT_EQ(scan.measured[i], original[i]);
  }
}

TEST(Deskewer, StaleSamplesAreNotUsed)
{
  // e.g. the IMU stopped publishing 5 s ago: no rotation compensation, odometry still used
  Deskewer deskewer;
  deskewer.addAngularVelocity(kStamp - 5.0, Eigen::Vector3d(0, 0, 0.5));
  deskewer.addLinearVelocity(kStamp - 0.05, Eigen::Vector3d(1, 0, 0));
  Scan scan = simulate([](double t) { return Eigen::Isometry3d(Eigen::Translation3d(t, 0, 0)); }, Eigen::Isometry3d::Identity());
  EXPECT_EQ(deskewer.deskew(scan.measured, scan.times, kStamp), DeskewSource::TRANSLATION);
}

TEST(Deskewer, ClockJumpInsideScanIsNotDeskewed)
{
  // A system clock jump of 15.5 h in the middle of a scan: the points after it carry +55688 s.
  // Deskewing would build a 55.7 M-entry pose table (~14 GB): the scan is left untouched instead
  Deskewer deskewer;
  addConstant(deskewer, Eigen::Vector3d(0, 0, 0.5), Eigen::Vector3d(1, 0, 0));
  Scan scan = simulate([](double t) { return Eigen::Isometry3d(Eigen::AngleAxisd(0.5 * t, Eigen::Vector3d::UnitZ())); }, Eigen::Isometry3d::Identity());
  for (size_t i = scan.times.size() / 2; i < scan.times.size(); ++i)
  {
    scan.times[i] += 55688.0;
  }
  const auto original = scan.measured;
  EXPECT_EQ(deskewer.deskew(scan.measured, scan.times, kStamp), DeskewSource::INVALID_TIMES);
  for (size_t i = 0; i < original.size(); ++i)
  {
    EXPECT_EQ(scan.measured[i], original[i]);
  }
}

TEST(Deskewer, NonFiniteSpanIsNotDeskewed)
{
  Deskewer deskewer;
  addConstant(deskewer, Eigen::Vector3d(0, 0, 0.5), Eigen::Vector3d::Zero(), true, false);
  std::vector<Point> points = { Point(10, 0, 0), Point(10, 1, 0) };
  std::vector<double> times = { -0.1, 1e300 };
  EXPECT_EQ(deskewer.deskew(points, times, kStamp), DeskewSource::INVALID_TIMES);
}

TEST(Deskewer, InvalidPointsAreSkipped)
{
  Deskewer deskewer;
  addConstant(deskewer, Eigen::Vector3d(0, 0, 0.5), Eigen::Vector3d::Zero(), true, false);
  std::vector<Point> points = { Point(NAN, NAN, NAN), Point(10, 0, 0) };
  std::vector<double> times = { -0.05, -0.1 };
  deskewer.deskew(points, times, kStamp);
  EXPECT_TRUE(std::isnan(points[0].x_));
  EXPECT_NEAR(std::atan2(points[1].y_, points[1].x_), -0.05, 1e-3);  // seen 0.1 s before a +0.05 rad turn
}

}  // namespace
}  // namespace vineslam_core
