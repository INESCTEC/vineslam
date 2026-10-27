#include <gtest/gtest.h>

#include <vineslam_core/backend/pose_graph.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace vineslam_core
{
namespace
{

constexpr float DEG = static_cast<float>(M_PI) / 180.0f;

// Robot driving a 0.5 m step arc in the plane: true poses
std::vector<Pose> truePath(int n)
{
  std::vector<Pose> path;
  float x = 0.0f, y = 0.0f, yaw = 0.0f;
  for (int i = 0; i < n; ++i)
  {
    path.emplace_back(x, y, 0.0f, 0.0f, 0.0f, yaw);
    x += 0.5f * std::cos(yaw);
    y += 0.5f * std::sin(yaw);
    yaw += 1.0f * DEG;
  }
  return path;
}

TEST(PoseGraph, ChainOnlyReproducesTheInput)
{
  PoseGraph graph;
  std::vector<Pose> pf = truePath(30);
  for (size_t i = 0; i < pf.size(); ++i)
  {
    pf[i].z_ = 0.01f * static_cast<float>(i);
    pf[i].P_ = -0.5f * DEG;
    graph.addKeyframe(i, pf[i]);
    graph.update();
  }
  ASSERT_EQ(graph.size(), pf.size());
  for (size_t i = 0; i < pf.size(); ++i)
  {
    const Pose e = graph.estimate(i);
    EXPECT_NEAR(e.x_, pf[i].x_, 1e-4f);
    EXPECT_NEAR(e.y_, pf[i].y_, 1e-4f);
    EXPECT_NEAR(e.z_, pf[i].z_, 1e-4f);
    EXPECT_NEAR(e.P_, pf[i].P_, 1e-5f);
    EXPECT_NEAR(e.Y_, pf[i].Y_, 1e-5f);
  }
  EXPECT_EQ(graph.getStats().pf_edges_, pf.size() - 1);
}

TEST(PoseGraph, AttitudeHoldsRollAndPitch)
{
  // The PF pitch drifts (0.2 deg per keyframe); the IMU gravity says the robot is level
  PoseGraphConfig config;
  config.prior_sigma_angle_ = 0.0017f;
  PoseGraph graph(config);
  const std::vector<Pose> truth = truePath(25);
  for (size_t i = 0; i < truth.size(); ++i)
  {
    Pose pf = truth[i];
    pf.P_ = 0.2f * DEG * static_cast<float>(i);
    pf.R_ = -0.1f * DEG * static_cast<float>(i);
    graph.addKeyframe(i, pf);
    graph.addAttitude(i, 0.0f, 0.0f);
    graph.update();
  }
  const Pose last = graph.estimate(truth.size() - 1);
  EXPECT_LT(std::abs(last.P_), 0.5f * DEG) << "PF pitch " << 0.2f * 24 << " deg";
  EXPECT_LT(std::abs(last.R_), 0.3f * DEG);
  EXPECT_EQ(graph.getStats().attitude_factors_, truth.size());
}

TEST(PoseGraph, GnssPullsADriftingChainAndToleratesAnOutlier)
{
  PoseGraphConfig config;
  config.gnss_lever_arm_ = Eigen::Vector3f(0.0f, -0.4f, 0.0f);
  PoseGraph graph(config);
  const std::vector<Pose> truth = truePath(60);
  // PF with a yaw drift of 0.1 deg per keyframe: positions diverge along the path
  float drift = 0.0f, x = 0.0f, y = 0.0f;
  for (size_t i = 0; i < truth.size(); ++i)
  {
    const float yaw = truth[i].Y_ + drift;
    graph.addKeyframe(i, Pose(x, y, 0.0f, 0.0f, 0.0f, yaw));
    if (i % 5 == 0)
    {
      // Antenna position of the true pose
      const float c = std::cos(truth[i].Y_), s = std::sin(truth[i].Y_);
      Eigen::Vector3d antenna(truth[i].x_ + c * 0.0f - s * -0.4f, truth[i].y_ + s * 0.0f + c * -0.4f, 0.0);
      if (i == 30)
      {
        antenna.x() += 10.0;  // outlier
      }
      graph.addGnss(i, antenna, 0.02, 1000.0);
    }
    graph.update();
    x += 0.5f * std::cos(yaw);
    y += 0.5f * std::sin(yaw);
    drift += 0.1f * DEG;
  }
  // Without GNSS the last PF position is ~1.5 m off; with it, centimetres
  const Pose last = graph.estimate(truth.size() - 1);
  EXPECT_NEAR(last.x_, truth.back().x_, 0.1f);
  EXPECT_NEAR(last.y_, truth.back().y_, 0.1f);
  const Pose middle = graph.estimate(30);
  EXPECT_NEAR(middle.x_, truth[30].x_, 0.15f) << "the 10 m outlier must not drag keyframe 30";
  EXPECT_EQ(graph.gnssFactors().size(), 12u);
}

TEST(PoseGraph, EdgeReferenceAvoidsDoubleCounting)
{
  // Keyframe 1 is re-anchored by +0.5 m in y (as the particles would be); the next PF pose is
  // relative to the re-anchored pose: the edge must be the true motion only
  PoseGraph graph;
  graph.addKeyframe(0, Pose(0.0f, 0.0f, 0.0f));
  graph.addKeyframe(1, Pose(1.0f, 0.0f, 0.0f));
  graph.update();
  const Pose corrected(1.0f, 0.5f, 0.0f);
  graph.setEdgeReference(corrected);
  graph.addKeyframe(2, Pose(2.0f, 0.5f, 0.0f));  // PF after the re-anchoring, moved 1 m forward
  graph.update();
  const Pose k1 = graph.estimate(1), k2 = graph.estimate(2);
  EXPECT_NEAR(k2.x_ - k1.x_, 1.0f, 1e-3f);
  EXPECT_NEAR(k2.y_ - k1.y_, 0.0f, 1e-3f) << "the 0.5 m correction must not enter the edge";
}

TEST(PoseGraph, KeyframeIdsMustBeConsecutive)
{
  PoseGraph graph;
  graph.addKeyframe(0, Pose());
  EXPECT_THROW(graph.addKeyframe(2, Pose()), std::invalid_argument);
}

}  // namespace
}  // namespace vineslam_core
