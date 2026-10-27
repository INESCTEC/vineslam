#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/measurement_models/correspondence_builder.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <string>

namespace vineslam_core
{
namespace
{

// One 20 x 20 m node (frame rotated by 90 deg by init(), as in the robot maps) with synthetic
// structures at the density of the real maps (~12 cm between features): a tilted planar wall, a
// slanted corner post and a compact cluster of ground points (vegetation-like, no plane)
class CorrespondenceBuilderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_corr_XXXXXX";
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

    // Wall: plane through wall_point_ with normal wall_normal_ (not aligned with any axis)
    wall_normal_ = Eigen::Vector3f(0.8f, 0.5f, 0.2f).normalized();
    const Eigen::Vector3f u = wall_normal_.cross(Eigen::Vector3f::UnitZ()).normalized();
    const Eigen::Vector3f w = wall_normal_.cross(u).normalized();
    std::normal_distribution<float> noise(0.0f, 0.003f);
    for (float a = -2.0f; a <= 2.0f; a += 0.12f)
    {
      for (float b = -1.0f; b <= 1.0f; b += 0.12f)
      {
        const Eigen::Vector3f p = wall_point_ + a * u + b * w + noise(rng_) * wall_normal_;
        map_->directInsert(Planar(Point(p.x(), p.y(), p.z()), 0, 0));
      }
    }

    // Post: line through post_point_ with direction post_dir_
    post_dir_ = Eigen::Vector3f(0.1f, -0.2f, 1.0f).normalized();
    for (float t = -1.0f; t <= 1.5f; t += 0.08f)
    {
      const Eigen::Vector3f p = post_point_ + t * post_dir_;
      map_->directInsert(Corner(Point(p.x() + noise(rng_), p.y() + noise(rng_), p.z()), 0, 0));
    }

    // Ground points at the corners of a 20 cm cube (a compact bush): thin enough in absolute
    // terms, but as thick as it is wide
    for (float dx : { -0.1f, 0.1f })
    {
      for (float dy : { -0.1f, 0.1f })
      {
        for (float dz : { -0.1f, 0.1f })
        {
          map_->directInsert(Point(scatter_.x() + dx, scatter_.y() + dy, scatter_.z() + dz));
        }
      }
    }
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  static Point toPoint(const Eigen::Vector3f& v)
  {
    return Point(v.x(), v.y(), v.z());
  }

  std::string folder_;
  std::unique_ptr<TopologicalMap> map_;
  std::mt19937 rng_{ 7 };
  Eigen::Vector3f wall_point_{ 3.0f, 2.0f, 1.0f };
  Eigen::Vector3f wall_normal_;
  Eigen::Vector3f post_point_{ -4.0f, 5.0f, 0.5f };
  Eigen::Vector3f post_dir_;
  Eigen::Vector3f scatter_{ -5.0f, -5.0f, 1.0f };
};

TEST_F(CorrespondenceBuilderTest, PlaneFitInMapFrame)
{
  CorrespondenceBuilder builder;
  const Tf identity;
  // Feature 3 cm in front of the wall
  const Point feature = toPoint(wall_point_ + 0.4f * wall_normal_.cross(Eigen::Vector3f::UnitZ()).normalized() + 0.03f * wall_normal_);
  GeometricCorrespondence c;
  ASSERT_EQ(builder.match(*map_, feature, FeatureKind::PLANAR, identity, c), MatchResult::MATCHED);
  EXPECT_EQ(c.type_, PrimitiveType::PLANE_FIT);
  EXPECT_GT(std::abs(c.direction_.dot(wall_normal_)), 0.99f);
  EXPECT_LT(c.thickness_, 0.01f);
  EXPECT_NEAR(std::abs(c.residual(identity)), 0.03f, 0.006f);

  // The plane comes from the map only: moving the robot along the normal changes the residual by
  // the same amount (up to the fitted normal's error), sliding it along the fitted plane does not
  const float r0 = c.residual(identity);
  Pose along_normal(0.02f * wall_normal_.x(), 0.02f * wall_normal_.y(), 0.02f * wall_normal_.z(), 0, 0, 0);
  EXPECT_NEAR(std::abs(c.residual(along_normal.toTf()) - r0), 0.02f, 5e-4f);
  const Eigen::Vector3f t = c.direction_.cross(Eigen::Vector3f::UnitZ()).normalized() * 0.1f;
  Pose along_wall(t.x(), t.y(), t.z(), 0, 0, 0);
  EXPECT_NEAR(c.residual(along_wall.toTf()), r0, 1e-4f);
}

TEST_F(CorrespondenceBuilderTest, LineFitInMapFrame)
{
  CorrespondenceBuilder builder;
  const Tf identity;
  const Eigen::Vector3f perp = post_dir_.cross(Eigen::Vector3f::UnitX()).normalized();
  const Point feature = toPoint(post_point_ + 0.3f * post_dir_ + 0.04f * perp);
  GeometricCorrespondence c;
  ASSERT_EQ(builder.match(*map_, feature, FeatureKind::CORNER, identity, c), MatchResult::MATCHED);
  EXPECT_EQ(c.type_, PrimitiveType::LINE_FIT);
  EXPECT_GT(std::abs(c.direction_.dot(post_dir_)), 0.99f);
  EXPECT_NEAR(c.residual(identity), 0.04f, 0.01f);
}

TEST_F(CorrespondenceBuilderTest, RejectsBadNeighbourhoods)
{
  CorrespondenceBuilder builder;
  const Tf identity;
  GeometricCorrespondence c;
  EXPECT_EQ(builder.match(*map_, toPoint(scatter_), FeatureKind::GROUND, identity, c), MatchResult::TOO_THICK) << "thickness " << c.thickness_;
  EXPECT_EQ(builder.match(*map_, Point(8.0f, -8.0f, 1.0f), FeatureKind::PLANAR, identity, c), MatchResult::FEW_NEIGHBOURS);
  EXPECT_EQ(builder.match(*map_, Point(50.0f, 50.0f, 0.0f), FeatureKind::PLANAR, identity, c), MatchResult::OUTSIDE_MAP);
  // The post seen as planar features: points on a line do not define a plane
  EXPECT_EQ(builder.match(*map_, toPoint(post_point_), FeatureKind::GROUND, identity, c), MatchResult::FEW_NEIGHBOURS);
}

TEST_F(CorrespondenceBuilderTest, BuildCountsPerKind)
{
  CorrespondenceBuilder builder;
  // Robot at (1, 1, 0) with yaw 0.5: features given in the robot frame
  const Pose robot(1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.5f);
  Tf tf = robot.toTf();
  const Tf inv = tf.inverse();
  const Eigen::Vector3f u = wall_normal_.cross(Eigen::Vector3f::UnitZ()).normalized();
  std::vector<Planar> planars;
  for (float a = -1.0f; a <= 1.0f; a += 0.5f)
  {
    planars.emplace_back(toPoint(wall_point_ + a * u) * inv, 0, 0);
  }
  std::vector<Corner> corners{ Corner(toPoint(post_point_) * inv, 0, 0) };
  std::vector<Point> ground{ toPoint(scatter_) * inv, Point(40.0f, 0.0f, 0.0f) };

  std::vector<GeometricCorrespondence> out;
  CorrespondenceBuildStats stats;
  builder.build(*map_, tf, corners, planars, ground, out, &stats);
  EXPECT_EQ(stats.planars_.queried_, planars.size());
  EXPECT_EQ(stats.planars_.matched_, planars.size());
  EXPECT_EQ(stats.corners_.matched_, 1u);
  EXPECT_EQ(stats.ground_.too_thick_, 1u);
  EXPECT_EQ(stats.ground_.outside_map_, 1u);
  EXPECT_EQ(out.size(), planars.size() + 1);
  // The wall is within 3 m of the robot; the ground point at 40 m (robot frame) is in the last band
  EXPECT_EQ(stats.planars_.queried_by_range_[0] + stats.planars_.queried_by_range_[1], planars.size());
  EXPECT_EQ(stats.planars_.matched_by_range_[0] + stats.planars_.matched_by_range_[1], planars.size());
  EXPECT_EQ(stats.ground_.queried_by_range_[CorrespondenceKindStats::RANGE_BANDS - 1], 1u);
  EXPECT_EQ(stats.ground_.too_thick_by_range_[0] + stats.ground_.too_thick_by_range_[1] + stats.ground_.too_thick_by_range_[2], 1u);
  for (const auto& c : out)
  {
    EXPECT_LT(std::abs(c.residual(tf)), 0.02f);
  }
}

TEST_F(CorrespondenceBuilderTest, AssociationCheck)
{
  CorrespondenceBuilder builder;
  const Eigen::Vector3f u = wall_normal_.cross(Eigen::Vector3f::UnitZ()).normalized();
  std::vector<Planar> planars;
  for (float a = -1.0f; a <= 1.0f; a += 0.25f)
  {
    planars.emplace_back(toPoint(wall_point_ + a * u), 0, 0);
  }
  std::vector<GeometricCorrespondence> out;
  builder.build(*map_, Tf(), {}, planars, {}, out);
  ASSERT_EQ(out.size(), planars.size());

  // Particles within a few cm / 0.2 deg of the reference pose: same planes
  std::normal_distribution<float> xy(0.0f, 0.02f), yaw(0.0f, 0.0035f);
  std::vector<Particle> close;
  for (int i = 0; i < 50; ++i)
  {
    close.emplace_back(i, Pose(xy(rng_), xy(rng_), 0.0f, 0.0f, 0.0f, yaw(rng_)));
  }
  const AssociationCheckStats ok = builder.checkAssociations(*map_, out, close, 100);
  EXPECT_EQ(ok.features_, planars.size());
  EXPECT_EQ(ok.pairs_, planars.size() * close.size());
  EXPECT_GT(static_cast<float>(ok.agree_), 0.95f * static_cast<float>(ok.pairs_));
  EXPECT_LT(ok.residual_diff_p95_, 0.01f);

  // A particle 3 m away sees no wall at all
  std::vector<Particle> far{ Particle(0, Pose(0.0f, -3.0f, 0.0f, 0.0f, 0.0f, 0.0f)) };
  const AssociationCheckStats bad = builder.checkAssociations(*map_, out, far, 100);
  EXPECT_EQ(bad.agree_, 0u);
  EXPECT_EQ(bad.particle_failed_ + bad.differ_, bad.pairs_);
}

}  // namespace
}  // namespace vineslam_core
