#include <gtest/gtest.h>

#include <vineslam_core/data_structures/maps/topological_map.h>

#include <cstdlib>
#include <filesystem>
#include <future>
#include <string>

namespace vineslam_core
{
namespace
{

class TopologicalMapRelease : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_nodes_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";

    Parameters params;
    params.grid_map_files_folder_ = folder_;
    params.gridmap_resolution_ = 0.25f;
    params.gridmap_height_ = 5.0f;
    params.gridmap_origin_z_ = -1.0f;
    map_ = std::make_unique<TopologicalMap>(params);

    node_a_ = addNode(0, 0.0f);
    node_b_ = addNode(1, 10.0f);
    map_->allocateNodeMap(node_a_);
    map_->allocateNodeMap(node_b_);
    ASSERT_TRUE(map_->map_[node_a_].grid_map_->directInsert(Corner(Point(5.0f, 5.0f, 0.5f), 0, 1)));
    ASSERT_TRUE(map_->map_[node_b_].grid_map_->directInsert(Corner(Point(15.0f, 5.0f, 0.5f), 0, 2)));
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  // 10 x 10 m node starting at x0
  vertex_t addNode(uint32_t index, float x0)
  {
    Node v;
    v.index_ = index;
    v.rectangle_.resize(4);
    v.aligned_rectangle_.resize(4);
    v.aligned_rectangle_[0].x_ = x0;
    v.aligned_rectangle_[0].y_ = 0.0f;
    v.aligned_rectangle_[2].x_ = x0 + 10.0f;
    v.aligned_rectangle_[2].y_ = 10.0f;
    v.center_.x_ = x0 + 5.0f;
    v.center_.y_ = 5.0f;
    v.rectangle_orientation_ = 0.0;
    v.has_file_ = false;
    vertex_t u = boost::add_vertex(v, map_->map_);
    map_->graph_vertexes_.push_back(u);
    return u;
  }

  std::string folder_;
  std::unique_ptr<TopologicalMap> map_;
  vertex_t node_a_{}, node_b_{};
};

TEST_F(TopologicalMapRelease, DetachRemovesNodeFromMapAndMarksPending)
{
  auto detached = map_->detachNodes({ node_a_ }, true);
  ASSERT_EQ(detached.size(), 1u);
  EXPECT_EQ(map_->map_[node_a_].grid_map_, nullptr);
  EXPECT_TRUE(map_->map_[node_a_].has_file_);
  EXPECT_TRUE(map_->isNodeWritePending(0));
  EXPECT_FALSE(map_->allocateNodeMapFromFile(node_a_));  // must not load a half-written file

  map_->writeAndReleaseNodes(detached);
  EXPECT_FALSE(map_->isNodeWritePending(0));
  EXPECT_TRUE(detached.empty());
  EXPECT_TRUE(std::filesystem::exists(folder_ + "map_0.xml"));
}

TEST_F(TopologicalMapRelease, RoundTripThroughFile)
{
  map_->deallocateNodes({ node_a_ }, true);
  ASSERT_TRUE(map_->allocateNodeMapFromFile(node_a_));
  ASSERT_NE(map_->map_[node_a_].grid_map_, nullptr);
  const auto corners = map_->map_[node_a_].grid_map_->getCorners();
  ASSERT_EQ(corners.size(), 1u);
  EXPECT_NEAR(corners[0].pos_.x_, 5.0f, 1e-3f);
  EXPECT_NEAR(corners[0].pos_.y_, 5.0f, 1e-3f);
}

TEST_F(TopologicalMapRelease, KeyframeMapIsLoadedAndReleasedWithTheNode)
{
  // The node's grid map and keyframe map on file, as the SLAM leaves them
  auto detached = map_->detachNodes({ node_a_ }, true);
  map_->writeAndReleaseNodes(detached);
  NodeKeyframeMap written;
  written.node_ = 0;
  written.corners_ = { Eigen::Vector3f(5.0f, 5.0f, 0.5f) };
  written.surfaces_ = { Eigen::Vector3f(4.0f, 6.0f, 0.0f), Eigen::Vector3f(6.0f, 4.0f, 0.0f) };
  written.write(NodeKeyframeMap::path(folder_, 0));

  // Not loaded unless asked (SLAM)
  ASSERT_TRUE(map_->allocateNodeMapFromFile(node_a_));
  EXPECT_EQ(map_->map_[node_a_].keyframe_map_, nullptr);
  auto again = map_->detachNodes({ node_a_ }, false);
  map_->writeAndReleaseNodes(again);

  // Localization: loaded with the grid map, released with it
  map_->setLoadKeyframeMaps(true);
  const uint64_t v0 = map_->keyframeMapsVersion();
  ASSERT_TRUE(map_->allocateNodeMapFromFile(node_a_));
  ASSERT_NE(map_->map_[node_a_].keyframe_map_, nullptr);
  EXPECT_GT(map_->keyframeMapsVersion(), v0);
  auto resident = map_->residentKeyframeMaps();
  ASSERT_EQ(resident.size(), 1u);
  EXPECT_EQ(resident[0]->surfaces_.size(), 2u);

  const uint64_t v1 = map_->keyframeMapsVersion();
  auto released = map_->detachNodes({ node_a_ }, false);
  map_->writeAndReleaseNodes(released);
  EXPECT_EQ(map_->map_[node_a_].keyframe_map_, nullptr);
  EXPECT_GT(map_->keyframeMapsVersion(), v1);
  EXPECT_TRUE(map_->residentKeyframeMaps().empty());
  EXPECT_EQ(resident[0]->corners_.size(), 1u) << "a map still in use (e.g. by a local map build) stays valid";
}

TEST_F(TopologicalMapRelease, NodesWithoutMapAreSkipped)
{
  map_->deallocateNodes({ node_a_ }, false);
  EXPECT_TRUE(map_->detachNodes({ node_a_ }, true).empty());  // used to dereference nullptr
}

TEST_F(TopologicalMapRelease, BackgroundWriteWhileQueryingOtherNodes)
{
  // Same pattern as the localization node: detach on this thread, write on a worker, keep
  // using the rest of the map meanwhile. Run under ThreadSanitizer to check for races.
  auto detached = std::make_shared<std::vector<TopologicalMap::DetachedNodeMap>>(map_->detachNodes({ node_a_ }, true));
  TopologicalMap* map = map_.get();
  auto task = std::async(std::launch::async, [map, detached]() { map->writeAndReleaseNodes(*detached); });

  size_t queries = 0;
  while (task.wait_for(std::chrono::seconds(0)) != std::future_status::ready || queries < 1000)
  {
    EXPECT_EQ(map_->map_[node_b_].grid_map_->getCorners().size(), 1u);
    map_->isNodeWritePending(0);
    ++queries;
  }
  task.get();

  EXPECT_FALSE(map_->isNodeWritePending(0));
  ASSERT_TRUE(map_->allocateNodeMapFromFile(node_a_));
  EXPECT_EQ(map_->map_[node_a_].grid_map_->getCorners().size(), 1u);
}

}  // namespace
}  // namespace vineslam_core
