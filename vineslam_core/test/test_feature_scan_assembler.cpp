#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/feature_scan_assembler.h>

namespace vineslam_core
{
namespace
{

std::vector<Corner> corners(int n)
{
  return std::vector<Corner>(n, Corner(Point(1.0f, 0.0f, 0.0f), 0, 0));
}

std::vector<Planar> planars(int n)
{
  return std::vector<Planar>(n, Planar(Point(0.0f, 1.0f, 0.0f), 0, 0));
}

SemiPlane ground(int n)
{
  SemiPlane g;
  g.points_.assign(n, Point(0.0f, 0.0f, -1.0f));
  return g;
}

TEST(FeatureScanAssembler, DeliversOnlyCompleteScans)
{
  FeatureScanAssembler a;
  a.addCorners(100, corners(1));
  a.addPlanars(100, planars(2));
  EXPECT_FALSE(a.hasNew());
  a.addGround(100, ground(3));
  ASSERT_TRUE(a.hasNew());
  EXPECT_EQ(a.peek().stamp_ns_, 100);
  FeatureScan s;
  ASSERT_TRUE(a.take(s));
  EXPECT_EQ(s.stamp_ns_, 100);
  EXPECT_EQ(s.corners_.size(), 1u);
  EXPECT_EQ(s.planars_.size(), 2u);
  EXPECT_EQ(s.ground_.points_.size(), 3u);
  EXPECT_FALSE(a.hasNew());
  EXPECT_FALSE(a.take(s));
  EXPECT_EQ(a.getStats().completed_, 1u);
  EXPECT_EQ(a.getStats().taken_, 1u);
}

TEST(FeatureScanAssembler, NeverMixesScans)
{
  FeatureScanAssembler a;
  // Scan 100 loses its ground message; scan 200 arrives in a different order
  a.addCorners(100, corners(1));
  a.addPlanars(100, planars(1));
  a.addGround(200, ground(5));
  a.addPlanars(200, planars(6));
  a.addCorners(200, corners(7));
  FeatureScan s;
  ASSERT_TRUE(a.take(s));
  EXPECT_EQ(s.stamp_ns_, 200);
  EXPECT_EQ(s.corners_.size(), 7u);
  EXPECT_EQ(s.planars_.size(), 6u);
  EXPECT_EQ(s.ground_.points_.size(), 5u);
  EXPECT_EQ(a.getStats().incomplete_, 1u);
}

TEST(FeatureScanAssembler, KeepsTheNewestCompleteScan)
{
  FeatureScanAssembler a;
  for (int64_t t : { 100, 200 })
  {
    a.addCorners(t, corners(1));
    a.addPlanars(t, planars(1));
    a.addGround(t, ground(static_cast<int>(t / 100)));
  }
  FeatureScan s;
  ASSERT_TRUE(a.take(s));
  EXPECT_EQ(s.stamp_ns_, 200);
  EXPECT_EQ(s.ground_.points_.size(), 2u);
  EXPECT_EQ(a.getStats().skipped_, 1u);
}

TEST(FeatureScanAssembler, IgnoresLateAndDuplicateParts)
{
  FeatureScanAssembler a;
  a.addCorners(200, corners(1));
  a.addPlanars(200, planars(1));
  a.addGround(200, ground(1));
  a.addCorners(100, corners(9));  // older scan
  a.addCorners(200, corners(9));  // duplicate of the completed scan
  EXPECT_EQ(a.getStats().out_of_order_, 2u);
  FeatureScan s;
  ASSERT_TRUE(a.take(s));
  EXPECT_EQ(s.corners_.size(), 1u);
  EXPECT_EQ(a.getStats().incomplete_, 0u);
}

TEST(FeatureScanAssembler, LegoSetsWhenRequired)
{
  FeatureScanAssembler a;
  a.requireLegoSets(true);
  a.addCorners(100, corners(1));
  a.addPlanars(100, planars(2));
  a.addGround(100, ground(3));
  EXPECT_FALSE(a.hasNew()) << "the LeGO-LOAM sets are missing";
  a.addLessFlat(100, planars(4));
  a.addLessSharp(100, corners(5));
  EXPECT_FALSE(a.hasNew());
  a.addOutliers(100, std::vector<Point>(6, Point(1.0f, 1.0f, 1.0f)));
  ASSERT_TRUE(a.hasNew());
  FeatureScan s;
  ASSERT_TRUE(a.take(s));
  EXPECT_EQ(s.less_flat_.size(), 4u);
  EXPECT_EQ(s.less_sharp_.size(), 5u);
  EXPECT_EQ(s.outliers_.size(), 6u);
}

}  // namespace
}  // namespace vineslam_core
