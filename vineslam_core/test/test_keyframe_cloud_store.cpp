#include <gtest/gtest.h>

#include <vineslam_core/algorithms/mapping/keyframe_cloud_store.h>
#include <vineslam_core/algorithms/mapping/keyframe_local_map.h>
#include <vineslam_core/algorithms/mapping/node_keyframe_map.h>

#include <cstdlib>
#include <filesystem>
#include <string>

namespace vineslam_core
{
namespace
{

class KeyframeCloudStoreTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_kfstore_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";
  }
  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  static KeyframeClouds clouds(size_t id, int n)
  {
    KeyframeClouds c;
    c.id_ = id;
    for (int i = 0; i < n; ++i)
    {
      const float v = static_cast<float>(id) + 0.1f * static_cast<float>(i);
      c.dense_corners_.emplace_back(v, 0.0f, 1.0f);
      c.dense_surfaces_.emplace_back(v, 1.0f, 0.0f);
      c.dense_surfaces_.emplace_back(v, 2.0f, 0.0f);
      c.dense_outliers_.emplace_back(v, 6.0f, 2.0f);
      c.corners_.emplace_back(Point(v, 3.0f, 0.5f, 7.0f), 4, i);
      c.planars_.emplace_back(Point(v, 4.0f, 0.5f, 8.0f), 5, i);
      c.ground_.emplace_back(v, 5.0f, -1.0f, 9.0f);
    }
    return c;
  }

  std::string folder_;
};

TEST_F(KeyframeCloudStoreTest, ReleaseWritesAndFreesThenLoadRestores)
{
  KeyframeCloudStore store(folder_);
  ASSERT_TRUE(store.add(3, 5.0f, 5.0f, clouds(0, 4)));
  ASSERT_TRUE(store.add(3, 5.0f, 5.0f, clouds(1, 2)));
  ASSERT_TRUE(store.add(4, 15.0f, 5.0f, clouds(2, 3)));
  EXPECT_EQ(store.residentKeyframes(), 3u);

  KeyframeCloudStore::Detached d = store.detach(3);
  EXPECT_EQ(d.clouds_.size(), 2u);
  EXPECT_FALSE(store.isResident(3));
  EXPECT_TRUE(store.isOnFile(3));
  EXPECT_EQ(store.find(3, 0), nullptr);
  EXPECT_EQ(store.residentKeyframes(), 1u) << "node 3 freed";
  EXPECT_TRUE(store.isWritePending(3));
  EXPECT_FALSE(store.load(3)) << "still being written";
  EXPECT_FALSE(store.add(3, 5.0f, 5.0f, clouds(5, 1))) << "on file: must be loaded first";

  store.writeAndRelease(d);
  EXPECT_FALSE(store.isWritePending(3));
  EXPECT_TRUE(std::filesystem::exists(store.path(3)));
  ASSERT_TRUE(store.load(3));
  EXPECT_TRUE(store.isResident(3));
  const KeyframeClouds* c = store.find(3, 0);
  ASSERT_NE(c, nullptr);
  const KeyframeClouds ref = clouds(0, 4);
  ASSERT_EQ(c->dense_surfaces_.size(), ref.dense_surfaces_.size());
  EXPECT_FLOAT_EQ(c->dense_surfaces_[3].x(), ref.dense_surfaces_[3].x());
  EXPECT_FLOAT_EQ(c->dense_corners_[2].z(), 1.0f);
  ASSERT_EQ(c->dense_outliers_.size(), 4u);
  EXPECT_FLOAT_EQ(c->dense_outliers_[1].y(), 6.0f);
  ASSERT_EQ(c->planars_.size(), 4u);
  EXPECT_FLOAT_EQ(c->planars_[1].pos_.intensity_, 8.0f);
  EXPECT_EQ(c->planars_[1].which_plane_, 5);
  EXPECT_EQ(c->corners_[3].id_, 3);
  EXPECT_FLOAT_EQ(c->ground_[2].y_, 5.0f);
  EXPECT_NE(store.find(3, 1), nullptr);
  EXPECT_EQ(store.nodes().size(), 2u);
  EXPECT_FLOAT_EQ(store.nodes().at(4).x(), 15.0f);

  // Once loaded, new keyframes can be added and the next release writes them all
  ASSERT_TRUE(store.add(3, 5.0f, 5.0f, clouds(5, 1)));
  KeyframeCloudStore::Detached d2 = store.detach(3);
  EXPECT_EQ(d2.clouds_.size(), 3u);
  store.writeAndRelease(d2);
  ASSERT_TRUE(store.load(3));
  EXPECT_NE(store.find(3, 5), nullptr);
}

TEST_F(KeyframeCloudStoreTest, CorruptFileIsRejected)
{
  KeyframeCloudStore store(folder_);
  ASSERT_TRUE(store.add(1, 0.0f, 0.0f, clouds(0, 2)));
  KeyframeCloudStore::Detached d = store.detach(1);
  store.writeAndRelease(d);
  std::filesystem::resize_file(store.path(1), 20);  // truncated
  EXPECT_FALSE(store.load(1));
  std::vector<KeyframeClouds> out;
  EXPECT_FALSE(KeyframeCloudStore::readFile(folder_ + "missing.bin", out));
}

TEST_F(KeyframeCloudStoreTest, NodeKeyframeMapRoundTripAndTruncatedFile)
{
  NodeKeyframeMap m;
  m.node_ = 42;
  for (int i = 0; i < 100; ++i)
  {
    m.corners_.emplace_back(0.1f * i, -2.5f, 1.25f);
    m.surfaces_.emplace_back(-0.3f * i, 7.0f, -0.5f);
    m.surfaces_.emplace_back(0.7f, 0.01f * i, 3.0f);
  }
  const std::string path = NodeKeyframeMap::path(folder_, m.node_);
  EXPECT_EQ(path, folder_ + "keyframe_map_42.bin");
  m.write(path);

  NodeKeyframeMap r;
  ASSERT_TRUE(r.read(path));
  EXPECT_EQ(r.node_, 42u);
  ASSERT_EQ(r.corners_.size(), m.corners_.size());
  ASSERT_EQ(r.surfaces_.size(), m.surfaces_.size());
  for (size_t i = 0; i < m.corners_.size(); ++i)
  {
    EXPECT_EQ(r.corners_[i], m.corners_[i]);
  }
  for (size_t i = 0; i < m.surfaces_.size(); ++i)
  {
    EXPECT_EQ(r.surfaces_[i], m.surfaces_[i]);
  }

  // Truncated, missing and foreign files are rejected
  std::filesystem::resize_file(path, std::filesystem::file_size(path) - 5);
  EXPECT_FALSE(NodeKeyframeMap().read(path));
  EXPECT_FALSE(NodeKeyframeMap().read(folder_ + "missing.bin"));
  KeyframeCloudStore::writeFile(folder_ + "other.bin", { clouds(1, 3) });
  EXPECT_FALSE(NodeKeyframeMap().read(folder_ + "other.bin"));
}

TEST(KeyframeLocalMapSources, BuildsFromExternalKeyframes)
{
  const std::vector<Eigen::Vector3f> corners = { { 0.0f, 0.0f, 0.0f } }, surfaces = { { 0.0f, 1.0f, 0.0f } };
  Eigen::Isometry3f a = Eigen::Isometry3f::Identity(), b = Eigen::Isometry3f::Identity();
  b.translation() = Eigen::Vector3f(5.0f, 0.0f, 0.0f);
  KeyframeLocalMap map;
  map.build({ { a, &corners, &surfaces }, { b, &corners, &surfaces } });
  EXPECT_EQ(map.corners().size(), 2u);
  EXPECT_EQ(map.surfaces().size(), 2u);
  EXPECT_EQ(map.points().size(), 4u);
}

}  // namespace
}  // namespace vineslam_core
