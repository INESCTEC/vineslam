#include <gtest/gtest.h>

#include <vineslam_core/algorithms/mapping/keyframes.h>

#include <algorithm>
#include <cmath>

namespace vineslam_core
{
namespace
{

constexpr float DEG = static_cast<float>(M_PI) / 180.0f;

TEST(KeyframeSelector, FirstKeyframeAndMotionThresholds)
{
  KeyframeSelector selector;
  EXPECT_EQ(selector.decide(Pose(5.0f, 5.0f, 0.0f), 1.0f), KeyframeDecision::CREATE);
  selector.accepted(Pose(5.0f, 5.0f, 0.0f));

  EXPECT_EQ(selector.decide(Pose(5.9f, 5.0f, 0.0f), 1.0f), KeyframeDecision::NOT_MOVED);
  EXPECT_EQ(selector.decide(Pose(6.0f, 5.0f, 0.0f), 1.0f), KeyframeDecision::CREATE);
  EXPECT_EQ(selector.decide(Pose(5.0f, 5.0f, 170.0f * DEG), 1.0f), KeyframeDecision::NOT_MOVED) << "rotation alone does not trigger";
  EXPECT_NEAR(selector.distanceSinceLast(Pose(5.0f, 8.0f, 0.0f)), 3.0f, 1e-6f);
}

TEST(KeyframeSelector, YawWrapsAround)
{
  KeyframeSelector selector;
  selector.accepted(Pose(0.0f, 0.0f, 179.0f * DEG));
  // -179 deg is 2 deg away, not 358
  EXPECT_NEAR(selector.rotationSinceLast(Pose(0.0f, 0.0f, -179.0f * DEG)), 2.0f * DEG, 1e-5f);
  EXPECT_EQ(selector.decide(Pose(0.0f, 0.0f, -179.0f * DEG), 1.0f), KeyframeDecision::NOT_MOVED);
}

TEST(KeyframeSelector, PostponedWhileMultimodal)
{
  KeyframeSelector selector;
  EXPECT_EQ(selector.decide(Pose(), 0.6f), KeyframeDecision::POSTPONED);
  selector.accepted(Pose());
  EXPECT_EQ(selector.decide(Pose(2.0f, 0.0f, 0.0f), 0.85f), KeyframeDecision::POSTPONED);
  // Once unimodal again it is created at once
  EXPECT_EQ(selector.decide(Pose(2.1f, 0.0f, 0.0f), 0.95f), KeyframeDecision::CREATE);
  // Not moved stays not moved whatever the clusters
  EXPECT_EQ(selector.decide(Pose(0.1f, 0.0f, 0.0f), 0.1f), KeyframeDecision::NOT_MOVED);
}

TEST(KeyframeStore, SequentialIdsAndMapPoses)
{
  KeyframeStore store;
  for (int i = 0; i < 3; ++i)
  {
    Keyframe k;
    k.id_ = 42;  // overwritten
    k.pose_ = Pose(static_cast<float>(i), 0.0f, 0.0f);
    k.node_ = static_cast<uint32_t>(10 + i);
    EXPECT_EQ(store.add(k), static_cast<size_t>(i));
  }
  ASSERT_EQ(store.size(), 3u);
  EXPECT_EQ(store.at(2).id_, 2u);
  EXPECT_FLOAT_EQ(store.at(1).pose_.x_, 1.0f);
  EXPECT_FLOAT_EQ(store.at(1).map_pose_.x_, 1.0f) << "map pose starts at the PF pose";
  EXPECT_EQ(store.back().node_, 12u);
  store.setMapPose(1, Pose(1.5f, 0.2f, 0.0f));
  EXPECT_FLOAT_EQ(store.at(1).map_pose_.x_, 1.5f);
  EXPECT_FLOAT_EQ(store.at(1).pose_.x_, 1.0f) << "the PF pose (graph edges) is kept";
}

}  // namespace
}  // namespace vineslam_core
