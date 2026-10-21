#include <gtest/gtest.h>

#include <vineslam_core/data_structures/maps/topological_map.h>

#include <cstdlib>
#include <filesystem>
#include <limits>
#include <random>
#include <string>

namespace vineslam_core
{
namespace
{

// 2 x 2 nodes of 10 m covering [-10, 10] x [-10, 10], built through the real init() (look-up
// table, node frames rotated by 90 deg as in the robot maps), with random features
class TopologicalMapQuery : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_query_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";

    Parameters params;
    params.gridmap_resolution_ = 0.25f;
    params.gridmap_height_ = 10.0f;
    params.gridmap_origin_z_ = -2.5f;
    params.map_output_folder_ = folder_;
    params.grid_map_files_folder_ = folder_;
    map_ = std::make_unique<TopologicalMap>(params);

    uint32_t index = 0;
    for (float x0 : { -10.0f, 0.0f })
    {
      for (float y0 : { -10.0f, 0.0f })
      {
        Node v;
        v.index_ = index++;
        v.rectangle_.resize(4);
        v.aligned_rectangle_.resize(4);
        v.rectangle_[0].x_ = x0;
        v.rectangle_[0].y_ = y0;
        v.rectangle_[1].x_ = x0;
        v.rectangle_[1].y_ = y0 + 10.0f;
        v.rectangle_[2].x_ = x0 + 10.0f;
        v.rectangle_[2].y_ = y0 + 10.0f;
        v.rectangle_[3].x_ = x0 + 10.0f;
        v.rectangle_[3].y_ = y0;
        v.center_.x_ = x0 + 5.0f;
        v.center_.y_ = y0 + 5.0f;
        v.rectangle_orientation_ = 0.0;
        v.has_file_ = false;
        map_->graph_vertexes_.push_back(boost::add_vertex(v, map_->map_));
      }
    }
    map_->active_nodes_ref_.resize(map_->graph_vertexes_.size());
    map_->init(0.0, nullptr, false);
    map_->getActiveNodes(Pose());
    for (const auto& node : map_->graph_vertexes_)
    {
      map_->allocateNodeMap(node);
    }

    std::uniform_real_distribution<float> xy(-9.8f, 9.8f), z(-1.0f, 2.0f);
    for (int i = 0; i < 3000; ++i)
    {
      map_->directInsert(Corner(Point(xy(rng_), xy(rng_), z(rng_)), 0, i));
      map_->directInsert(Planar(Point(xy(rng_), xy(rng_), z(rng_)), 0, i));
      map_->directInsert(Point(xy(rng_), xy(rng_), z(rng_)));
    }
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  // Nearest squared distance with the new copy-free API
  template <typename Feature>
  static float nearestNew(TopologicalMap& map, const Point& query, int radius, int kind)
  {
    float best = std::numeric_limits<float>::max();
    auto visit = [&](const Feature& f, const Point& q) {
      const Point& p = position(f);
      best = std::min(best, (p.x_ - q.x_) * (p.x_ - q.x_) + (p.y_ - q.y_) * (p.y_ - q.y_) + (p.z_ - q.z_) * (p.z_ - q.z_));
      return true;
    };
    if constexpr (std::is_same_v<Feature, Corner>)
    {
      map.forEachCornerNear(query, radius, visit);
    }
    else if constexpr (std::is_same_v<Feature, Planar>)
    {
      map.forEachPlanarNear(query, radius, visit);
    }
    else
    {
      map.forEachGroundPointNear(query, radius, visit);
    }
    (void)kind;
    return best;
  }

  // Nearest squared distance with the v2 API (copies + rotation to the map frame)
  template <typename Feature>
  static float nearestOld(const std::vector<Feature>& candidates, const Point& query)
  {
    float best = std::numeric_limits<float>::max();
    for (const auto& f : candidates)
    {
      const Point& p = position(f);
      best = std::min(best, (p.x_ - query.x_) * (p.x_ - query.x_) + (p.y_ - query.y_) * (p.y_ - query.y_) + (p.z_ - query.z_) * (p.z_ - query.z_));
    }
    return best;
  }

  static const Point& position(const Corner& f)
  {
    return f.pos_;
  }
  static const Point& position(const Planar& f)
  {
    return f.pos_;
  }
  static const Point& position(const Point& f)
  {
    return f;
  }

  std::string folder_;
  std::unique_ptr<TopologicalMap> map_;
  std::mt19937 rng_{ 3 };
};

TEST_F(TopologicalMapQuery, RadiusZeroMatchesCopyingApi)
{
  std::uniform_real_distribution<float> xy(-9.9f, 9.9f), z(-1.2f, 2.2f);
  int compared = 0, found = 0;
  for (int i = 0; i < 5000; ++i)
  {
    const Point q(xy(rng_), xy(rng_), z(rng_));
    const float c_old = nearestOld(map_->getCorners(q.x_, q.y_, q.z_), q);
    const float p_old = nearestOld(map_->getPlanars(q.x_, q.y_, q.z_), q);
    const float g_old = nearestOld(map_->getGroundPoints(q.x_, q.y_, q.z_), q);
    const float c_new = nearestNew<Corner>(*map_, q, 0, 0);
    const float p_new = nearestNew<Planar>(*map_, q, 0, 1);
    const float g_new = nearestNew<Point>(*map_, q, 0, 2);
    for (auto [o, n] : { std::pair<float, float>{ c_old, c_new }, { p_old, p_new }, { g_old, g_new } })
    {
      ++compared;
      if (o == std::numeric_limits<float>::max())
      {
        EXPECT_EQ(n, std::numeric_limits<float>::max());
      }
      else
      {
        ++found;
        EXPECT_NEAR(o, n, 1e-4f);
      }
    }
  }
  EXPECT_GT(found, 100);  // the test must actually exercise matches
  RecordProperty("compared", compared);
}

TEST_F(TopologicalMapQuery, RadiusOneFindsNeighboursAcrossCellBorders)
{
  // Queries close to a feature (< 15 cm) but in another cell: missed with radius 0, found with 1
  std::uniform_real_distribution<float> offset(-0.15f, 0.15f);
  int border_cases = 0;
  for (int i = 0; i < 200 && border_cases < 20; ++i)
  {
    const auto corners = map_->getCorners();
    const Point& f = corners[i % corners.size()].pos_;
    const Point q(f.x_ + offset(rng_), f.y_ + offset(rng_), f.z_);
    const float d2 = (q.x_ - f.x_) * (q.x_ - f.x_) + (q.y_ - f.y_) * (q.y_ - f.y_);
    if (nearestNew<Corner>(*map_, q, 0, 0) > d2 + 1e-6f)
    {
      ++border_cases;
      EXPECT_LE(nearestNew<Corner>(*map_, q, 1, 0), d2 + 1e-5f);
    }
  }
  EXPECT_GT(border_cases, 0);
}

TEST_F(TopologicalMapQuery, NoMatchesOutsideMapHeightOrArea)
{
  EXPECT_EQ(nearestNew<Corner>(*map_, Point(1.0f, 1.0f, 50.0f), 1, 0), std::numeric_limits<float>::max());
  EXPECT_EQ(nearestNew<Planar>(*map_, Point(1.0f, 1.0f, -50.0f), 1, 1), std::numeric_limits<float>::max());
  EXPECT_EQ(nearestNew<Point>(*map_, Point(500.0f, 500.0f, 0.0f), 1, 2), std::numeric_limits<float>::max());
}

}  // namespace
}  // namespace vineslam_core
