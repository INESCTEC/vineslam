#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/measurement_models/lidar_measurement_model.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <string>

namespace vineslam_core
{
namespace
{

GeometricCorrespondence planeCorrespondence(const Eigen::Vector3f& feature, const Eigen::Vector3f& point, const Eigen::Vector3f& normal, float thickness = 0.0f)
{
  GeometricCorrespondence c;
  c.feature_ = Point(feature.x(), feature.y(), feature.z());
  c.point_ = point;
  c.direction_ = normal.normalized();
  c.thickness_ = thickness;
  c.type_ = PrimitiveType::PLANE_FIT;
  c.kind_ = FeatureKind::PLANAR;
  return c;
}

TEST(LiDARMeasurementModel, Name)
{
  LiDARMeasurementModel model(LiDARMeasurementModelConfig{}, nullptr);
  EXPECT_EQ(model.getName(), "LiDARMeasurementModel");
}

TEST(RobustCost, GaussianForSmallResidualsLogarithmicForLarge)
{
  RobustCostConfig config;
  config.sigma_sensor_ = 0.03f;
  config.kernel_scale_ = 3.0f;
  size_t used = 0;
  auto cost_at = [&](float r) {
    const std::vector<GeometricCorrespondence> one{ planeCorrespondence({ 0, 0, r }, { 0, 0, 0 }, { 0, 0, 1 }) };
    return robustCost(one, Tf(), config, used);
  };
  // Small residual: ~ u^2 / 2
  EXPECT_NEAR(cost_at(0.003f), 0.5f * 0.01f, 1e-4f);
  EXPECT_EQ(used, 1u);
  // Symmetric and increasing
  EXPECT_FLOAT_EQ(cost_at(0.05f), cost_at(-0.05f));
  EXPECT_LT(cost_at(0.05f), cost_at(0.10f));
  // Large residuals: 1 m costs far less than the quadratic would (0.5 * (1 / 0.03)^2 = 555)
  EXPECT_NEAR(cost_at(1.0f), 4.5f * std::log1p(std::pow(1.0f / 0.03f / 3.0f, 2.0f)), 1e-3f);  // ~21.7
  EXPECT_LT(cost_at(1.0f), 0.05f * 555.0f);
  EXPECT_LT(cost_at(10.0f) - cost_at(1.0f), 0.5f * 9.0f * std::log(100.0f) + 1e-3f);
}

TEST(RobustCost, ThicknessLowersTheWeight)
{
  RobustCostConfig config;
  size_t used = 0;
  const std::vector<GeometricCorrespondence> thin{ planeCorrespondence({ 0, 0, 0.05f }, { 0, 0, 0 }, { 0, 0, 1 }, 0.0f) };
  const std::vector<GeometricCorrespondence> thick{ planeCorrespondence({ 0, 0, 0.05f }, { 0, 0, 0 }, { 0, 0, 1 }, 0.05f) };
  EXPECT_LT(robustCost(thick, Tf(), config, used), robustCost(thin, Tf(), config, used));
}

TEST(RobustCost, CornersOnlyWhenEnabled)
{
  GeometricCorrespondence line = planeCorrespondence({ 0.1f, 0, 0 }, { 0, 0, 0 }, { 0, 0, 1 });
  line.type_ = PrimitiveType::LINE_FIT;
  line.kind_ = FeatureKind::CORNER;
  const std::vector<GeometricCorrespondence> corrs{ line, planeCorrespondence({ 0, 0, 0.01f }, { 0, 0, 0 }, { 0, 0, 1 }) };
  RobustCostConfig config;
  size_t used = 0;
  const float without = robustCost(corrs, Tf(), config, used);
  EXPECT_EQ(used, 1u);
  config.use_corners_ = true;
  EXPECT_GT(robustCost(corrs, Tf(), config, used), without);
  EXPECT_EQ(used, 2u);
}

// Synthetic room (floor + three walls, one of them oblique, map features ~12 cm apart) in one
// 20 x 20 m node; scans are sampled from the same surfaces at a known robot pose
class PointToPlaneRoom : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_p2p_XXXXXX";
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

    sampleSurfaces(0.0f, [&](const Eigen::Vector3f& p, bool ground) {
      if (ground)
      {
        map_->directInsert(Point(p.x(), p.y(), p.z()));
      }
      else
      {
        map_->directInsert(Planar(Point(p.x(), p.y(), p.z()), 0, 0));
      }
    });
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  // Floor z = 0 and walls x = 4, y = 3 and an oblique one, sampled every 12 cm from `phase`
  template <typename Visit>
  static void sampleSurfaces(float phase, Visit&& visit)
  {
    const float step = 0.12f;
    for (float a = -3.0f + phase; a <= 3.5f; a += step)
    {
      for (float b = -2.5f + phase; b <= 2.5f; b += step)
      {
        visit(Eigen::Vector3f(a, b, 0.0f), true);
      }
    }
    for (float a = -2.5f + phase; a <= 2.5f; a += step)
    {
      for (float h = 0.2f + phase; h <= 2.0f; h += step)
      {
        visit(Eigen::Vector3f(4.0f, a, h), false);
        visit(Eigen::Vector3f(a, 3.0f, h), false);
        // Oblique wall through (-2, -2), direction (1, -1)
        visit(Eigen::Vector3f(-2.0f + 0.7071f * a, -2.0f - 0.7071f * a, h), false);
      }
    }
  }

  // Scan of the room seen from `robot` (map points offset by half a grid step, in the robot frame)
  void scanFrom(const Pose& robot, std::vector<Planar>& planars, std::vector<Point>& ground) const
  {
    Tf inv = robot.toTf().inverse();
    sampleSurfaces(0.06f, [&](const Eigen::Vector3f& p, bool is_ground) {
      const Point q = Point(p.x(), p.y(), p.z()) * inv;
      if (is_ground)
      {
        ground.push_back(q);
      }
      else
      {
        planars.emplace_back(q, 0, 0);
      }
    });
  }

  LiDARMeasurementModelConfig p2pConfig() const
  {
    LiDARMeasurementModelConfig config;
    config.likelihood_ = LiDARLikelihood::POINT_TO_PLANE;
    config.use_corners_ = false;
    return config;
  }

  // Particles on a grid of x/y/yaw offsets around `center`, uniform weights
  static std::vector<Particle> gridParticles(const Pose& center, float dxy, float dyaw)
  {
    std::vector<Particle> particles;
    for (int i = -2; i <= 2; ++i)
    {
      for (int j = -2; j <= 2; ++j)
      {
        for (int k = -2; k <= 2; ++k)
        {
          Pose p = center;
          p.x_ += i * dxy;
          p.y_ += j * dxy;
          p.Y_ += k * dyaw;
          particles.emplace_back(static_cast<int>(particles.size()), p, 1.0f);
        }
      }
    }
    return particles;
  }

  static size_t best(const std::vector<Particle>& particles)
  {
    return std::max_element(particles.begin(), particles.end(), [](const Particle& a, const Particle& b) { return a.weight_ < b.weight_; }) - particles.begin();
  }

  std::string folder_;
  std::unique_ptr<TopologicalMap> map_;
  const Pose truth_{ 0.5f, 0.3f, 0.0f, 0.0f, 0.0f, 0.1f };
};

TEST_F(PointToPlaneRoom, TruePoseGetsTheHighestWeight)
{
  std::vector<Planar> planars;
  std::vector<Point> ground;
  scanFrom(truth_, planars, ground);
  LiDARMeasurementModel model(p2pConfig(), map_.get());
  model.updateFeatures({}, planars, ground);

  // Grid centred 3 cm / 0.3 deg away from the truth, which is one of its points: the shared
  // correspondences are built at the (wrong) grid mean, not at the truth
  Pose center = truth_;
  center.x_ -= 0.03f;
  center.Y_ -= 0.0052f;
  auto particles = gridParticles(center, 0.03f, 0.0052f);
  model.applyMeasurementModel(particles);

  const Particle& b = particles[best(particles)];
  EXPECT_NEAR(b.pose_.x_, truth_.x_, 1e-4f);
  EXPECT_NEAR(b.pose_.y_, truth_.y_, 1e-4f);
  EXPECT_NEAR(b.pose_.Y_, truth_.Y_, 1e-4f);
  const auto& d = model.getCorrespondenceDiagnostics();
  EXPECT_GT(d.used_, (planars.size() + ground.size()) / 2);
  EXPECT_GT(d.ess_, 0.0f);
  EXPECT_LT(d.ess_, 1.0f);
}

TEST_F(PointToPlaneRoom, OutliersDoNotMoveTheBestParticle)
{
  std::vector<Planar> planars;
  std::vector<Point> ground;
  scanFrom(truth_, planars, ground);
  // 20 % of the planar features replaced by a "car": a dense box of points 0.3-0.8 m in front of
  // the x = 4 wall, all on one side (a biased outlier set, the worst case)
  std::mt19937 rng(11);
  std::uniform_real_distribution<float> ox(3.2f, 3.7f), oy(-1.0f, 1.0f), oz(0.3f, 1.5f);
  Tf inv = truth_.toTf().inverse();
  for (size_t i = 0; i < planars.size(); i += 5)
  {
    planars[i] = Planar(Point(ox(rng), oy(rng), oz(rng)) * inv, 0, 0);
  }
  LiDARMeasurementModel model(p2pConfig(), map_.get());
  model.updateFeatures({}, planars, ground);
  auto particles = gridParticles(truth_, 0.03f, 0.0052f);
  model.applyMeasurementModel(particles);
  const Particle& b = particles[best(particles)];
  EXPECT_NEAR(b.pose_.x_, truth_.x_, 1e-4f);
  EXPECT_NEAR(b.pose_.y_, truth_.y_, 1e-4f);
  EXPECT_NEAR(b.pose_.Y_, truth_.Y_, 1e-4f);

  // Control: with a (practically) quadratic cost the same outliers pull the best particle away
  auto quadratic = p2pConfig();
  quadratic.robust_cost_.kernel_scale_ = 1000.0f;
  LiDARMeasurementModel model_q(quadratic, map_.get());
  model_q.updateFeatures({}, planars, ground);
  auto particles_q = gridParticles(truth_, 0.03f, 0.0052f);
  model_q.applyMeasurementModel(particles_q);
  const Particle& bq = particles_q[best(particles_q)];
  EXPECT_GT(std::abs(bq.pose_.x_ - truth_.x_) + std::abs(bq.pose_.y_ - truth_.y_) + std::abs(bq.pose_.Y_ - truth_.Y_), 0.01f);
}

TEST_F(PointToPlaneRoom, TemperingControlsTheEffectiveSampleSize)
{
  std::vector<Planar> planars;
  std::vector<Point> ground;
  scanFrom(truth_, planars, ground);
  float last_ess = 2.0f;
  for (float effective : { 1.0f, 10.0f, 100.0f, 1000.0f })
  {
    auto config = p2pConfig();
    config.effective_features_ = effective;
    LiDARMeasurementModel model(config, map_.get());
    model.updateFeatures({}, planars, ground);
    auto particles = gridParticles(truth_, 0.02f, 0.0035f);
    model.applyMeasurementModel(particles);
    const float ess = model.getCorrespondenceDiagnostics().ess_;
    EXPECT_LT(ess, last_ess) << "effective_features " << effective;
    EXPECT_TRUE(std::isfinite(ess));
    for (const auto& p : particles)
    {
      EXPECT_TRUE(std::isfinite(p.weight_));
    }
    last_ess = ess;
  }
  EXPECT_LT(last_ess, 0.05f);  // 1000 "independent" features: (almost) a single particle survives
}

TEST_F(PointToPlaneRoom, NoCorrespondencesLeavesWeightsUnchanged)
{
  // Features far outside the mapped room
  std::vector<Planar> planars{ Planar(Point(9.0f, 9.0f, 1.0f), 0, 0) };
  LiDARMeasurementModel model(p2pConfig(), map_.get());
  model.updateFeatures({}, planars, {});
  auto particles = gridParticles(truth_, 0.03f, 0.0052f);
  model.applyMeasurementModel(particles);
  EXPECT_EQ(model.getCorrespondenceDiagnostics().used_, 0u);
  for (const auto& p : particles)
  {
    EXPECT_FLOAT_EQ(p.weight_, 1.0f);
  }
}

}  // namespace
}  // namespace vineslam_core
