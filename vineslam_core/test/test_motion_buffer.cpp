#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/motion_buffer.h>
#include <vineslam_core/data_structures/geometry/point.h>

#include <cmath>

namespace vineslam_core
{
namespace
{

constexpr float kTol = 1e-4f;

TEST(MotionBuffer, IdentityWhenNotMoving)
{
  MotionBuffer buffer;
  buffer.add(0.0, 1.0, 2.0, 0.3);
  buffer.add(0.1, 1.0, 2.0, 0.3);
  Tf tf;
  ASSERT_TRUE(buffer.relativeTransform(0.0, 0.1, tf));
  const Point p = Point(5.0f, -1.0f, 0.5f) * tf;
  EXPECT_NEAR(p.x_, 5.0f, kTol);
  EXPECT_NEAR(p.y_, -1.0f, kTol);
  EXPECT_NEAR(p.z_, 0.5f, kTol);
}

TEST(MotionBuffer, RotationInPlace)
{
  // Robot turns +90 deg in place: a wall point straight ahead at t0 is on the right (-y) at t1
  MotionBuffer buffer;
  buffer.add(0.0, 0.0, 0.0, 0.0);
  buffer.add(1.0, 0.0, 0.0, M_PI / 2);
  Tf tf;
  ASSERT_TRUE(buffer.relativeTransform(0.0, 1.0, tf));
  const Point p = Point(10.0f, 0.0f, 0.0f) * tf;
  EXPECT_NEAR(p.x_, 0.0f, kTol);
  EXPECT_NEAR(p.y_, -10.0f, kTol);
}

TEST(MotionBuffer, TranslationAlongHeading)
{
  // Robot heading +90 deg moves 1 m forward (+y in the world): a point 3 m ahead is 2 m ahead
  MotionBuffer buffer;
  buffer.add(0.0, 0.0, 0.0, M_PI / 2);
  buffer.add(1.0, 0.0, 1.0, M_PI / 2);
  Tf tf;
  ASSERT_TRUE(buffer.relativeTransform(0.0, 1.0, tf));
  const Point p = Point(3.0f, 0.0f, 0.0f) * tf;
  EXPECT_NEAR(p.x_, 2.0f, kTol);
  EXPECT_NEAR(p.y_, 0.0f, kTol);
}

TEST(MotionBuffer, InterpolatesBetweenSamples)
{
  // Constant yaw rate; the transform from t=0.25 to t=0.75 is a 0.5 * rate rotation
  MotionBuffer buffer;
  const double rate = 0.4;
  for (int i = 0; i <= 10; ++i)
  {
    buffer.add(0.1 * i, 0.0, 0.0, rate * 0.1 * i);
  }
  Tf tf;
  ASSERT_TRUE(buffer.relativeTransform(0.25, 0.75, tf));
  const Point p = Point(1.0f, 0.0f, 0.0f) * tf;
  EXPECT_NEAR(std::atan2(p.y_, p.x_), -rate * 0.5, kTol);
}

TEST(MotionBuffer, HandlesYawWrapAround)
{
  MotionBuffer buffer;
  buffer.add(0.0, 0.0, 0.0, M_PI - 0.05);
  buffer.add(0.1, 0.0, 0.0, -M_PI + 0.05);  // +0.1 rad across the wrap
  Tf tf;
  ASSERT_TRUE(buffer.relativeTransform(0.0, 0.1, tf));
  const Point p = Point(1.0f, 0.0f, 0.0f) * tf;
  EXPECT_NEAR(std::atan2(p.y_, p.x_), -0.1, kTol);
}

TEST(MotionBuffer, RejectsTimesOutsideWindow)
{
  MotionBuffer buffer(1.0);
  for (int i = 0; i <= 30; ++i)
  {
    buffer.add(0.1 * i, 0.0, 0.0, 0.0);
  }
  Tf tf;
  EXPECT_FALSE(buffer.relativeTransform(1.0, 3.0, tf));  // older than max_age
  EXPECT_FALSE(buffer.relativeTransform(2.5, 3.5, tf));  // in the future
  EXPECT_TRUE(buffer.relativeTransform(2.5, 3.0, tf));
}

TEST(MotionBuffer, IgnoresNonIncreasingTimestamps)
{
  MotionBuffer buffer;
  buffer.add(1.0, 0.0, 0.0, 0.0);
  buffer.add(0.5, 5.0, 5.0, 1.0);
  EXPECT_DOUBLE_EQ(buffer.oldest(), 1.0);
  EXPECT_DOUBLE_EQ(buffer.newest(), 1.0);
}

}  // namespace
}  // namespace vineslam_core
