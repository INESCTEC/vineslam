/**
 * @file test_constant_memory.cpp
 * @brief Memory of a long one-way SLAM run (v3 S5): the topological map nodes and the keyframe
 *        scans beyond 50 m are written to file and freed, so the resident memory must not grow
 *        with the distance travelled.
 *
 * The robot drives 2 km straight, a keyframe every 0.3 m. At every keyframe, as the localization
 * node: the nodes its features fall in are allocated and the features inserted, its scans are
 * stored in the node containing it, and the nodes (and their keyframe scans) whose centre is
 * beyond 50 m are detached, written and freed. The resident memory (RSS, after giving the freed
 * heap back to the system) is sampled every 250 m.
 */

#include <gtest/gtest.h>

#include <vineslam_core/algorithms/mapping/keyframe_cloud_store.h>
#include <vineslam_core/data_structures/maps/topological_map.h>

#include <malloc.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace vineslam_core
{
namespace
{

constexpr float NODE_SIZE = 10.0f;
constexpr float TRACK = 2000.0f;
constexpr float KEYFRAME_STEP = 0.3f;
constexpr float RELEASE_DISTANCE = 50.0f;  // TopologicalMap::deactivateNodes, manageKeyframeResidency

double residentMb()
{
  malloc_trim(0);  // freed heap back to the system, so that RSS shows what is still allocated
  std::ifstream statm("/proc/self/statm");
  long size = 0, resident = 0;
  statm >> size >> resident;
  return static_cast<double>(resident) * static_cast<double>(sysconf(_SC_PAGESIZE)) / (1024.0 * 1024.0);
}

class ConstantMemory : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_memory_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";
    Parameters params;
    params.grid_map_files_folder_ = folder_;
    params.gridmap_resolution_ = 0.25f;
    params.gridmap_height_ = 5.0f;
    params.gridmap_origin_z_ = -1.0f;
    params.map_output_folder_ = folder_;
    map_ = std::make_unique<TopologicalMap>(params);
    // A 20 m wide strip of 10 m nodes along the track
    uint32_t index = 0;
    for (float x0 = -60.0f; x0 < TRACK + 60.0f; x0 += NODE_SIZE)
    {
      for (float y0 = -10.0f; y0 < 10.0f; y0 += NODE_SIZE)
      {
        Node v;
        v.index_ = index++;
        v.rectangle_.resize(4);
        v.aligned_rectangle_.resize(4);
        v.rectangle_[0].x_ = x0;
        v.rectangle_[0].y_ = y0;
        v.rectangle_[1].x_ = x0;
        v.rectangle_[1].y_ = y0 + NODE_SIZE;
        v.rectangle_[2].x_ = x0 + NODE_SIZE;
        v.rectangle_[2].y_ = y0 + NODE_SIZE;
        v.rectangle_[3].x_ = x0 + NODE_SIZE;
        v.rectangle_[3].y_ = y0;
        v.center_.x_ = x0 + NODE_SIZE / 2.0f;
        v.center_.y_ = y0 + NODE_SIZE / 2.0f;
        v.rectangle_orientation_ = 0.0;
        v.has_file_ = false;
        map_->graph_vertexes_.push_back(boost::add_vertex(v, map_->map_));
      }
    }
    map_->active_nodes_ref_.resize(map_->graph_vertexes_.size());
    map_->init(0.0, nullptr, false);  // look-up table (a few seconds for this strip)
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  std::string folder_;
  std::unique_ptr<TopologicalMap> map_;
};

TEST_F(ConstantMemory, LongOneWayRunKeepsTheResidentMemoryBounded)
{
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> along(-20.0f, 20.0f), across(-9.0f, 9.0f), height(0.0f, 2.0f);
  KeyframeCloudStore store(folder_);

  std::vector<double> rss;
  size_t max_nodes = 0, max_keyframes = 0, released_nodes = 0;
  size_t id = 0;
  double next_sample = 0.0;
  for (float x = 0.0f; x <= TRACK; x += KEYFRAME_STEP, ++id)
  {
    const Pose pose(x, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    // Filter features of the scan (robot frame), inserted into the topological map
    std::vector<Planar> planars;
    for (int i = 0; i < 200; ++i)
    {
      planars.emplace_back(Point(along(rng), across(rng), height(rng)), 0, i);
    }
    map_->getActiveNodes(pose);
    map_->allocateNodes(pose, planars);
    for (const auto& p : planars)
    {
      Planar in_map = p;
      in_map.pos_.x_ += x;
      map_->directInsert(in_map);
    }
    // Keyframe scans (scan-to-map clouds and filter features), in the node containing the keyframe
    KeyframeClouds clouds;
    clouds.id_ = id;
    for (int i = 0; i < 1500; ++i)
    {
      clouds.dense_surfaces_.emplace_back(along(rng), across(rng), height(rng));
    }
    for (int i = 0; i < 300; ++i)
    {
      clouds.dense_corners_.emplace_back(along(rng), across(rng), height(rng));
      clouds.dense_outliers_.emplace_back(along(rng), across(rng), height(rng));
    }
    clouds.planars_ = planars;
    vertex_t vertex;
    ASSERT_TRUE(map_->getNode(Point(x, 0.0f, 0.0f), vertex));
    const uint32_t node = map_->map_[vertex].index_;
    ASSERT_TRUE(store.add(node, map_->map_[vertex].center_.x_, map_->map_[vertex].center_.y_, std::move(clouds)));

    // Release beyond 50 m: topological nodes and keyframe scans (written synchronously here)
    std::vector<vertex_t> far;
    map_->deactivateNodes(pose, far);
    auto detached = map_->detachNodes(far, true);
    released_nodes += detached.size();
    map_->writeAndReleaseNodes(detached);
    std::vector<uint32_t> to_release;
    for (const auto& kv : store.nodes())
    {
      if (store.isResident(kv.first) && std::hypot(kv.second.x() - x, kv.second.y()) > RELEASE_DISTANCE)
      {
        to_release.push_back(kv.first);
      }
    }
    for (uint32_t n : to_release)
    {
      auto d = store.detach(n);
      store.writeAndRelease(d);
    }

    max_nodes = std::max(max_nodes, map_->allocated_nodes_vertexes_.size());
    max_keyframes = std::max(max_keyframes, store.residentKeyframes());
    if (x >= next_sample)
    {
      rss.push_back(residentMb());
      std::printf("%6.0f m: RSS %6.1f MB, %zu nodes allocated, %zu keyframe scans resident (%zu keyframes)\n", x, rss.back(), map_->allocated_nodes_vertexes_.size(), store.residentKeyframes(), id + 1);
      next_sample += 250.0;
    }
  }

  // Resident nodes and scans: those within 50 m (about 100 m of track x 20 m), whatever the distance
  EXPECT_GT(released_nodes, 350u);
  EXPECT_LE(max_nodes, 26u);
  EXPECT_LE(max_keyframes, static_cast<size_t>(2.0f * (RELEASE_DISTANCE + NODE_SIZE) / KEYFRAME_STEP));
  // RSS: once the first 100 m are behind, flat (allocator noise of a few MB), while the 6700
  // keyframes and 400 nodes would take ~200 MB if nothing were released
  ASSERT_GE(rss.size(), 8u);
  const double plateau = rss[1];  // 250 m
  for (size_t k = 2; k < rss.size(); ++k)
  {
    EXPECT_LT(rss[k] - plateau, 15.0) << "RSS grows with the distance: " << rss[k] << " MB at " << 250 * k << " m vs " << plateau << " MB at 250 m";
  }
}

}  // namespace
}  // namespace vineslam_core
