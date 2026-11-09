#include <gtest/gtest.h>

#include <vineslam_core/algorithms/mapping/keyframe_cloud_store.h>
#include <vineslam_core/algorithms/mapping/map_2d.h>
#include <vineslam_core/serialization/map_2d_writer.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>

namespace vineslam_core
{
namespace
{

Map2DConfig config()
{
  Map2DConfig c;
  c.resolution_ = 0.1f;
  c.obstacle_min_height_ = 0.3f;
  c.obstacle_max_height_ = 2.0f;
  c.ground_search_radius_ = 1.0f;
  c.min_obstacle_points_ = 1;
  c.trajectory_free_radius_ = 0.5f;
  return c;
}

/** Ground z = f(x, y) sampled every 0.05 m over [x0, x1] x [y0, y1] */
template <typename F>
void addGroundPatch(Map2DBuilder& b, float x0, float x1, float y0, float y1, F f)
{
  for (float x = x0; x <= x1 + 1e-4f; x += 0.05f)
  {
    for (float y = y0; y <= y1 + 1e-4f; y += 0.05f)
    {
      b.addGround(Eigen::Vector3f(x, y, f(x, y)));
    }
  }
}

/** Cell containing (x, y) (image order: row 0 = max y) */
Map2DCell cellAt(const Map2D& m, double x, double y)
{
  const auto col = static_cast<int64_t>(std::floor((x - m.origin_x_) / m.resolution_));
  const auto iy = static_cast<int64_t>(std::floor((y - m.origin_y_) / m.resolution_));
  EXPECT_GE(col, 0);
  EXPECT_GE(iy, 0);
  EXPECT_LT(col, m.width_);
  EXPECT_LT(iy, m.height_);
  return m.at(static_cast<uint32_t>(col), static_cast<uint32_t>(m.height_ - 1 - iy));
}

TEST(Map2D, FlatGroundWithAWall)
{
  Map2DBuilder b(config());
  addGroundPatch(b, 0.0f, 10.0f, 0.0f, 10.0f, [](float, float) { return 0.0f; });
  ASSERT_TRUE(b.finishGround());
  for (float y = 0.0f; y <= 10.0f; y += 0.05f)
  {
    for (float z = 0.0f; z <= 1.5f; z += 0.1f)
    {
      b.addObstacleCandidate(Eigen::Vector3f(5.02f, y, z));
    }
  }
  const Map2D m = b.build();
  EXPECT_NEAR(m.width_, 100u, 1u);  // 10 m at 0.1 m (+1 if the last sample lands on x = 10.0)
  EXPECT_NEAR(m.origin_x_, 0.0, 1e-9);
  EXPECT_NEAR(m.origin_y_, 0.0, 1e-9);
  EXPECT_EQ(cellAt(m, 5.05, 3.0), Map2DCell::OCCUPIED);
  EXPECT_EQ(cellAt(m, 5.05, 9.95), Map2DCell::OCCUPIED);
  EXPECT_EQ(cellAt(m, 4.95, 3.0), Map2DCell::FREE);
  EXPECT_EQ(cellAt(m, 1.0, 1.0), Map2DCell::FREE);
}

TEST(Map2D, SlopeIsNotAnObstacleButARowOnItIs)
{
  // 20 % slope along x: 2 m of rise over the map, far more than the obstacle band's lower limit
  Map2DBuilder b(config());
  auto ground = [](float x, float) { return 0.2f * x; };
  addGroundPatch(b, 0.0f, 10.0f, 0.0f, 4.0f, ground);
  ASSERT_TRUE(b.finishGround());
  // Points just above the ground everywhere (grass, noise): not obstacles
  for (float x = 0.0f; x <= 10.0f; x += 0.05f)
  {
    b.addObstacleCandidate(Eigen::Vector3f(x, 1.0f, ground(x, 1.0f) + 0.1f));
  }
  // A vine row along x at y = 3, 1 m above the local ground
  for (float x = 0.0f; x <= 10.0f; x += 0.05f)
  {
    b.addObstacleCandidate(Eigen::Vector3f(x, 3.02f, ground(x, 3.0f) + 1.0f));
  }
  // Canopy 3 m above the ground over y = 2: above the band, left out
  for (float x = 0.0f; x <= 10.0f; x += 0.05f)
  {
    b.addObstacleCandidate(Eigen::Vector3f(x, 2.02f, ground(x, 2.0f) + 3.0f));
  }
  const Map2D m = b.build();
  for (double x = 0.5; x < 9.5; x += 1.0)
  {
    EXPECT_EQ(cellAt(m, x, 1.05), Map2DCell::FREE) << "x " << x;
    EXPECT_EQ(cellAt(m, x, 2.05), Map2DCell::FREE) << "x " << x;
    EXPECT_EQ(cellAt(m, x, 3.05), Map2DCell::OCCUPIED) << "x " << x;
  }
}

TEST(Map2D, LocalGroundFromNeighboursAndNoGroundNoObstacle)
{
  Map2DBuilder b(config());
  // Ground on [0, 4] x [0, 4] except a hole [1.5, 2.5) x [1.5, 2.5) (under a trunk): no ground points there
  for (float x = 0.0f; x <= 4.0f; x += 0.05f)
  {
    for (float y = 0.0f; y <= 4.0f; y += 0.05f)
    {
      if (x >= 1.5f && x < 2.5f && y >= 1.5f && y < 2.5f)
      {
        continue;
      }
      b.addGround(Eigen::Vector3f(x, y, 0.5f));
    }
  }
  ASSERT_TRUE(b.finishGround());
  // Trunk in the hole: 1 m above the neighbours' ground (0.5 m), 1.5 m in absolute z
  b.addObstacleCandidate(Eigen::Vector3f(2.02f, 2.02f, 1.5f));
  // Same height relative to z = 0 but inside the band only if the ground were at 0: not an obstacle
  b.addObstacleCandidate(Eigen::Vector3f(3.02f, 3.02f, 0.6f));
  // Outside the grid: ignored (no crash)
  b.addObstacleCandidate(Eigen::Vector3f(50.0f, 50.0f, 1.0f));
  const Map2D m = b.build();
  EXPECT_EQ(cellAt(m, 2.05, 2.05), Map2DCell::OCCUPIED);
  EXPECT_EQ(cellAt(m, 1.75, 1.75), Map2DCell::UNKNOWN);  // in the hole, no ground, no trajectory
  EXPECT_EQ(cellAt(m, 3.05, 3.05), Map2DCell::FREE);
}

TEST(Map2D, TrajectoryMarksFreeAndUnknownElsewhere)
{
  Map2DBuilder b(config());
  b.addTrajectory(0.0f, 0.0f);
  b.addTrajectory(3.0f, 0.0f);
  ASSERT_TRUE(b.finishGround());
  // No ground at all: an obstacle point has no local ground and is left out
  b.addObstacleCandidate(Eigen::Vector3f(0.05f, 0.05f, 1.0f));
  const Map2D m = b.build();
  EXPECT_EQ(cellAt(m, 0.05, 0.05), Map2DCell::FREE);
  EXPECT_EQ(cellAt(m, 3.05, 0.35), Map2DCell::FREE);
  EXPECT_EQ(cellAt(m, 1.5, 0.0), Map2DCell::UNKNOWN);
}

TEST(Map2D, NothingInPassOne)
{
  Map2DBuilder b(config());
  EXPECT_FALSE(b.finishGround());
  b.addObstacleCandidate(Eigen::Vector3f(0.0f, 0.0f, 1.0f));
  EXPECT_EQ(b.build().width_, 0u);
}

TEST(Map2D, PixelConventionOfTheMapYaml)
{
  // One occupied cell: its pixel (col, row) maps back to its centre with
  // x = origin_x + (col + 0.5) res, y = origin_y + (height - row - 0.5) res (protocol DSS-comm §6.2)
  Map2DBuilder b(config());
  addGroundPatch(b, -3.0f, 2.0f, -1.0f, 4.0f, [](float, float) { return 0.0f; });
  ASSERT_TRUE(b.finishGround());
  const float ox = -1.23f, oy = 2.71f;
  b.addObstacleCandidate(Eigen::Vector3f(ox, oy, 1.0f));
  const Map2D m = b.build();
  int found = 0;
  for (uint32_t row = 0; row < m.height_; ++row)
  {
    for (uint32_t col = 0; col < m.width_; ++col)
    {
      if (m.at(col, row) == Map2DCell::OCCUPIED)
      {
        ++found;
        const double x = m.origin_x_ + (col + 0.5) * m.resolution_;
        const double y = m.origin_y_ + (m.height_ - row - 0.5) * m.resolution_;
        EXPECT_LE(std::abs(x - ox), 0.5 * m.resolution_ + 1e-6);
        EXPECT_LE(std::abs(y - oy), 0.5 * m.resolution_ + 1e-6);
      }
    }
  }
  EXPECT_EQ(found, 1);
}

class Map2DFilesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_map2d_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";
  }
  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }
  static std::string read(const std::string& path)
  {
    std::ifstream in(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  std::string folder_;
};

TEST_F(Map2DFilesTest, WritesMapServerFormat)
{
  Map2D m;
  m.resolution_ = 0.1f;
  m.origin_x_ = -1.5;
  m.origin_y_ = 2.25;
  m.width_ = 3;
  m.height_ = 2;
  m.cells_ = { Map2DCell::FREE, Map2DCell::OCCUPIED, Map2DCell::UNKNOWN, Map2DCell::UNKNOWN, Map2DCell::FREE, Map2DCell::OCCUPIED };
  std::string error;
  ASSERT_TRUE(writeMap2D(folder_ + "map_2d", m, Map2DDatum{}, &error)) << error;

  const std::string pgm = read(folder_ + "map_2d/map.pgm");
  const std::string header = "P5\n3 2\n255\n";
  ASSERT_EQ(pgm.size(), header.size() + 6);
  EXPECT_EQ(pgm.substr(0, header.size()), header);
  const std::string data = pgm.substr(header.size());
  EXPECT_EQ(static_cast<uint8_t>(data[0]), 254);
  EXPECT_EQ(static_cast<uint8_t>(data[1]), 0);
  EXPECT_EQ(static_cast<uint8_t>(data[2]), 205);
  EXPECT_EQ(static_cast<uint8_t>(data[5]), 0);

  const std::string yaml = read(folder_ + "map_2d/map.yaml");
  EXPECT_NE(yaml.find("image: map.pgm\n"), std::string::npos);
  EXPECT_NE(yaml.find("mode: trinary\n"), std::string::npos);
  EXPECT_NE(yaml.find("resolution: 0.1\n"), std::string::npos);
  EXPECT_NE(yaml.find("origin: [-1.5000, 2.2500, 0.0]\n"), std::string::npos);
  EXPECT_EQ(yaml.find("datum_"), std::string::npos);
  EXPECT_FALSE(std::filesystem::exists(folder_ + "map_2d/map.yaml.tmp"));
}

TEST_F(Map2DFilesTest, WritesTheDatumWithFullPrecision)
{
  Map2D m;
  m.resolution_ = 0.1f;
  m.width_ = 1;
  m.height_ = 1;
  m.cells_ = { Map2DCell::FREE };
  Map2DDatum d;
  d.valid_ = true;
  d.latitude_ = 41.1656610912;
  d.longitude_ = -7.5535168761;
  d.altitude_ = 123.456;
  ASSERT_TRUE(writeMap2D(folder_, m, d, nullptr));
  const std::string yaml = read(folder_ + "map.yaml");
  EXPECT_NE(yaml.find("datum_latitude: 41.1656610912\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("datum_longitude: -7.5535168761\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("datum_altitude: 123.456\n"), std::string::npos) << yaml;
}

TEST_F(Map2DFilesTest, RefusesAnEmptyMap)
{
  std::string error;
  EXPECT_FALSE(writeMap2D(folder_, Map2D{}, Map2DDatum{}, &error));
  EXPECT_FALSE(error.empty());
}

TEST_F(Map2DFilesTest, FromKeyframeFilesAtTheirPoses)
{
  // Keyframe 0: flat ground around the robot and a post 2 m ahead, robot frame
  KeyframeClouds c0;
  c0.id_ = 0;
  for (float x = -3.0f; x <= 3.0f; x += 0.05f)
  {
    for (float y = -3.0f; y <= 3.0f; y += 0.05f)
    {
      c0.ground_.emplace_back(x, y, 0.0f);
    }
  }
  for (float z = 0.0f; z <= 1.5f; z += 0.1f)
  {
    c0.dense_corners_.emplace_back(2.02f, 0.02f, z);
  }
  // Keyframe 1: no pose given, so skipped (its post would be at (0, 2))
  KeyframeClouds c1 = c0;
  c1.id_ = 1;
  c1.dense_corners_.clear();
  for (float z = 0.0f; z <= 1.5f; z += 0.1f)
  {
    c1.dense_corners_.emplace_back(0.02f, 2.02f, z);
  }
  const std::string file = folder_ + "keyframes_7.bin";
  KeyframeCloudStore::writeFile(file, { c0, c1 });

  // Keyframe 0 at (10, 5), yaw 90 deg: the post lands at (10, 7)
  Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
  T.linear() = Eigen::AngleAxisf(static_cast<float>(M_PI / 2.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3f(10.0f, 5.0f, 0.3f);
  const std::unordered_map<size_t, Eigen::Isometry3f> poses = { { 0, T } };

  Map2D m;
  std::string error;
  ASSERT_TRUE(buildMap2DFromKeyframeFiles({ file }, poses, config(), m, &error)) << error;
  EXPECT_EQ(cellAt(m, 9.95, 7.05), Map2DCell::OCCUPIED);
  EXPECT_EQ(cellAt(m, 10.5, 5.5), Map2DCell::FREE);
  int occupied = 0;
  for (const auto c : m.cells_)
  {
    occupied += c == Map2DCell::OCCUPIED;
  }
  EXPECT_EQ(occupied, 1);

  EXPECT_FALSE(buildMap2DFromKeyframeFiles({ folder_ + "missing.bin" }, poses, config(), m, &error));
  EXPECT_NE(error.find("missing.bin"), std::string::npos);
}

}  // namespace
}  // namespace vineslam_core
