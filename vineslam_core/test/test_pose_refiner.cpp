#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/pose_refiner.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <string>

namespace vineslam_core
{
namespace
{

constexpr float DEG = static_cast<float>(M_PI) / 180.0f;

// A vine-row-like corridor at the density of the real maps (~12 cm between features): two
// parallel walls (y = +-1.5 m) along x in [-6, 4], an end wall at x = 5 and a flat floor at
// z = -1 m. Scans are synthesised from a true pose; the refiner starts from a perturbed one.
class PoseRefinerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_refiner_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";

    Parameters params;
    params.gridmap_resolution_ = 0.25f;
    params.gridmap_height_ = 10.0f;
    params.gridmap_origin_z_ = -2.5f;
    params.map_output_folder_ = folder_;
    params.grid_map_files_folder_ = folder_;
    map_ = std::make_unique<TopologicalMap>(params);

    Node v;
    v.index_ = 0;
    v.rectangle_.resize(4);
    v.aligned_rectangle_.resize(4);
    v.rectangle_[0].x_ = -10.0f;
    v.rectangle_[0].y_ = -10.0f;
    v.rectangle_[1].x_ = -10.0f;
    v.rectangle_[1].y_ = 10.0f;
    v.rectangle_[2].x_ = 10.0f;
    v.rectangle_[2].y_ = 10.0f;
    v.rectangle_[3].x_ = 10.0f;
    v.rectangle_[3].y_ = -10.0f;
    v.center_.x_ = 0.0f;
    v.center_.y_ = 0.0f;
    v.rectangle_orientation_ = 0.0;
    v.has_file_ = false;
    map_->graph_vertexes_.push_back(boost::add_vertex(v, map_->map_));
    map_->active_nodes_ref_.resize(1);
    map_->init(0.0, nullptr, false);
    map_->getActiveNodes(Pose());
    map_->allocateNodeMap(map_->graph_vertexes_[0]);

    std::normal_distribution<float> noise(0.0f, 0.003f);
    for (float a = -6.0f; a <= 4.0f; a += 0.12f)
    {
      for (float z = -0.9f; z <= 1.5f; z += 0.12f)
      {
        map_->directInsert(Planar(Point(a, 1.5f + noise(rng_), z), 0, 0));
        map_->directInsert(Planar(Point(a, -1.5f + noise(rng_), z), 0, 0));
      }
      for (float y = -1.4f; y <= 1.4f; y += 0.12f)
      {
        map_->directInsert(Point(a, y, -1.0f + noise(rng_)));
      }
    }
    for (float y = -1.4f; y <= 1.4f; y += 0.12f)
    {
      for (float z = -0.9f; z <= 1.5f; z += 0.12f)
      {
        map_->directInsert(Planar(Point(5.0f + noise(rng_), y, z), 0, 0));
      }
    }
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  // Scan of the side walls (and the end wall if requested) seen from true_pose, in the robot frame
  void makeScan(const Pose& true_pose, bool end_wall, std::vector<Planar>& planars, std::vector<Point>& ground)
  {
    Tf tf = true_pose.toTf();
    const Tf inv = tf.inverse();
    std::normal_distribution<float> noise(0.0f, 0.005f);
    planars.clear();
    ground.clear();
    // Offset from the map grid: scan points never coincide with map points
    for (float a = -4.95f; a <= 3.5f; a += 0.3f)
    {
      for (float z = -0.75f; z <= 1.3f; z += 0.4f)
      {
        planars.emplace_back(Point(a, 1.5f + noise(rng_), z) * inv, 0, 0);
        planars.emplace_back(Point(a, -1.5f + noise(rng_), z) * inv, 0, 0);
      }
      for (float y = -1.25f; y <= 1.3f; y += 0.5f)
      {
        ground.push_back(Point(a, y, -1.0f + noise(rng_)) * inv);
      }
    }
    if (end_wall)
    {
      for (float y = -1.3f; y <= 1.3f; y += 0.2f)
      {
        for (float z = -0.75f; z <= 1.3f; z += 0.4f)
        {
          planars.emplace_back(Point(5.0f + noise(rng_), y, z) * inv, 0, 0);
        }
      }
    }
  }

  std::string folder_;
  std::unique_ptr<TopologicalMap> map_;
  std::mt19937 rng_{ 11 };
};

TEST_F(PoseRefinerTest, WellConstrainedConverges)
{
  const Pose truth(0.2f, 0.1f, 0.0f, 0.0f, 0.0f, 0.03f);
  std::vector<Planar> planars;
  std::vector<Point> ground;
  makeScan(truth, true, planars, ground);

  PoseRefiner refiner;
  const Pose start(truth.x_ + 0.06f, truth.y_ - 0.05f, 0.0f, 0.0f, 0.0f, truth.Y_ + 1.0f * DEG);
  const RefineResult r = refiner.refine(*map_, start, planars, ground);
  ASSERT_EQ(r.outcome_, RefineOutcome::ACCEPTED);
  EXPECT_EQ(r.degenerate_dirs_, 0);
  EXPECT_NEAR(r.pose_.x_, truth.x_, 0.005f);
  EXPECT_NEAR(r.pose_.y_, truth.y_, 0.003f);
  EXPECT_NEAR(r.pose_.Y_, truth.Y_, 0.05f * DEG);
  EXPECT_LT(r.final_cost_, r.initial_cost_);
  EXPECT_NEAR(r.dx_, -0.06f, 0.005f);
  // Roll, pitch and z are not touched
  EXPECT_EQ(r.pose_.z_, start.z_);
  EXPECT_EQ(r.pose_.R_, start.R_);
  EXPECT_EQ(r.pose_.P_, start.P_);
}

TEST_F(PoseRefinerTest, CorridorKeepsTheUnobservedDirection)
{
  // Only the side walls are seen: translation along the corridor is not observable
  const Pose truth(0.2f, 0.1f, 0.0f, 0.0f, 0.0f, 0.03f);
  std::vector<Planar> planars;
  std::vector<Point> ground;
  makeScan(truth, false, planars, ground);

  PoseRefiner refiner;
  const Pose start(truth.x_ + 0.08f, truth.y_ + 0.04f, 0.0f, 0.0f, 0.0f, truth.Y_ - 0.8f * DEG);
  const RefineResult r = refiner.refine(*map_, start, planars, ground);
  ASSERT_EQ(r.outcome_, RefineOutcome::ACCEPTED);
  EXPECT_EQ(r.degenerate_dirs_, 1);
  // The weak direction is along the robot heading (the corridor)
  EXPECT_LT(r.weak_dir_heading_, 5.0f * DEG);
  // x stays at the particle filter value (8 cm off), up to the noise of the fitted wall normals
  EXPECT_NEAR(r.pose_.x_, start.x_, 0.002f);
  EXPECT_NEAR(r.pose_.y_, truth.y_, 0.003f);
  EXPECT_NEAR(r.pose_.Y_, truth.Y_, 0.05f * DEG);
}

TEST_F(PoseRefinerTest, RobustToOutliers)
{
  const Pose truth(-0.5f, -0.2f, 0.0f, 0.0f, 0.0f, -0.02f);
  std::vector<Planar> planars;
  std::vector<Point> ground;
  makeScan(truth, true, planars, ground);
  // 30 % of the planars become vegetation-like points 20 to 40 cm in front of the walls
  Tf tf = truth.toTf();
  const Tf inv = tf.inverse();
  std::uniform_real_distribution<float> off(0.2f, 0.4f);
  for (size_t i = 0; i < planars.size(); i += 3)
  {
    Point X = planars[i].pos_ * tf;
    X.y_ += X.y_ > 0.0f ? -off(rng_) : off(rng_);
    planars[i].pos_ = X * inv;
  }

  PoseRefiner refiner;
  const Pose start(truth.x_ - 0.05f, truth.y_ + 0.05f, 0.0f, 0.0f, 0.0f, truth.Y_ + 1.0f * DEG);
  const RefineResult r = refiner.refine(*map_, start, planars, ground);
  ASSERT_EQ(r.outcome_, RefineOutcome::ACCEPTED);
  EXPECT_NEAR(r.pose_.x_, truth.x_, 0.01f);
  EXPECT_NEAR(r.pose_.y_, truth.y_, 0.01f);
  EXPECT_NEAR(r.pose_.Y_, truth.Y_, 0.1f * DEG);
}

TEST_F(PoseRefinerTest, RejectsLargeCorrections)
{
  const Pose truth(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  std::vector<Planar> planars;
  std::vector<Point> ground;
  makeScan(truth, true, planars, ground);

  PoseRefiner refiner;
  const Pose start(0.0f, 0.25f, 0.0f, 0.0f, 0.0f, 0.0f);
  const RefineResult r = refiner.refine(*map_, start, planars, ground);
  EXPECT_EQ(r.outcome_, RefineOutcome::TOO_LARGE);
  EXPECT_GT(std::hypot(r.dx_, r.dy_), refiner.getConfig().max_correction_xy_);
  // Rejected: the output is the initial pose
  EXPECT_EQ(r.pose_.x_, start.x_);
  EXPECT_EQ(r.pose_.y_, start.y_);
  EXPECT_EQ(r.pose_.Y_, start.Y_);
}

TEST_F(PoseRefinerTest, FewCorrespondencesOutsideTheMap)
{
  std::vector<Planar> planars{ Planar(Point(40.0f, 0.0f, 0.0f), 0, 0) };
  PoseRefiner refiner;
  const RefineResult r = refiner.refine(*map_, Pose(), planars, {});
  EXPECT_EQ(r.outcome_, RefineOutcome::FEW_CORRESPONDENCES);
  EXPECT_EQ(r.used_, 0u);
}

PoseRefinerConfig groundConfig()
{
  PoseRefinerConfig config;
  config.dofs_ = { false, false, true, true, true, false };
  config.min_normal_z_ = std::cos(20.0f * DEG);
  return config;
}

TEST_F(PoseRefinerTest, GroundObservesZRollPitch)
{
  const Pose truth(0.2f, 0.1f, 0.05f, 0.6f * DEG, -1.2f * DEG, 0.03f);
  std::vector<Planar> planars;
  std::vector<Point> ground;
  makeScan(truth, true, planars, ground);

  PoseRefiner refiner(groundConfig());
  const Pose start(truth.x_, truth.y_, truth.z_ + 0.08f, truth.R_ - 1.0f * DEG, truth.P_ + 1.0f * DEG, truth.Y_);
  const RefineResult r = refiner.refine(*map_, start, {}, ground);
  ASSERT_EQ(r.outcome_, RefineOutcome::ACCEPTED);
  EXPECT_EQ(r.degenerate_dirs_, 0);
  EXPECT_NEAR(r.pose_.z_, truth.z_, 0.005f);
  EXPECT_NEAR(r.pose_.R_, truth.R_, 0.1f * DEG);
  EXPECT_NEAR(r.pose_.P_, truth.P_, 0.1f * DEG);
  EXPECT_NEAR(r.dz_, -0.08f, 0.005f);
  // x, y and yaw are not touched
  EXPECT_EQ(r.pose_.x_, start.x_);
  EXPECT_EQ(r.pose_.y_, start.y_);
  EXPECT_EQ(r.pose_.Y_, start.Y_);
  EXPECT_LE(r.used_, ground.size());
}

TEST_F(PoseRefinerTest, GroundIgnoresWalls)
{
  // Only walls in the scan: no ground plane passes the normal test
  const Pose truth(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  std::vector<Planar> planars;
  std::vector<Point> ground;
  makeScan(truth, true, planars, ground);
  std::vector<Point> wall_points;
  for (const auto& p : planars)
  {
    if (p.pos_.z_ > 0.0f)  // well above the floor (z = -1 m): only wall planes nearby
    {
      wall_points.push_back(p.pos_);
    }
  }
  ASSERT_GT(wall_points.size(), 30u);
  PoseRefiner refiner(groundConfig());
  const RefineResult r = refiner.refine(*map_, Pose(0.0f, 0.0f, 0.05f, 0.0f, 0.0f, 0.0f), {}, wall_points);
  EXPECT_EQ(r.outcome_, RefineOutcome::FEW_CORRESPONDENCES);
}

TEST_F(PoseRefinerTest, GroundRejectsLargeSteps)
{
  const Pose truth(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  std::vector<Planar> planars;
  std::vector<Point> ground;
  makeScan(truth, true, planars, ground);
  PoseRefinerConfig config = groundConfig();
  config.max_correction_z_ = 0.05f;
  PoseRefiner refiner(config);
  const Pose start(0.0f, 0.0f, 0.1f, 0.0f, 0.0f, 0.0f);
  const RefineResult r = refiner.refine(*map_, start, {}, ground);
  EXPECT_EQ(r.outcome_, RefineOutcome::TOO_LARGE);
  EXPECT_NEAR(r.dz_, -0.1f, 0.01f);
  EXPECT_EQ(r.pose_.z_, start.z_);
}

TEST(DominantCluster, PicksTheHeavierMode)
{
  // Two modes 1 m apart (repeated vine rows): 70 % / 30 % of the particles, uniform weights
  std::vector<Particle> particles;
  std::mt19937 rng(3);
  std::normal_distribution<float> n(0.0f, 0.03f), nyaw(0.0f, 0.3f * DEG);
  for (int i = 0; i < 100; ++i)
  {
    const float y = i < 70 ? 0.0f : 1.0f;
    particles.emplace_back(i, Pose(2.0f + n(rng), y + n(rng), 0.1f, 0.0f, 0.0f, 3.13f + nyaw(rng)), 0.01f);
  }
  PoseRefiner refiner;
  float mass = 0.0f;
  const Pose p = refiner.dominantClusterPose(particles, mass);
  EXPECT_NEAR(mass, 0.7f, 1e-4f);
  EXPECT_NEAR(p.x_, 2.0f, 0.02f);
  EXPECT_NEAR(p.y_, 0.0f, 0.02f);
  EXPECT_NEAR(p.z_, 0.1f, 1e-5f);
  // Yaw near +-pi: averaged as offsets, no wrap-around
  EXPECT_NEAR(std::remainder(p.Y_ - 3.13f, 2.0f * static_cast<float>(M_PI)), 0.0f, 0.2f * DEG);
}

}  // namespace
}  // namespace vineslam_core
