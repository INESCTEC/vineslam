/**
 * @file test_topological_map_parser.cpp
 * @brief Topological map file round trip (the localization loads the map written by the SLAM):
 *        latitudes / longitudes kept to the precision written (a float loses up to ~0.2 m), and a
 *        missing or truncated file is reported instead of blocking.
 */

#include <gtest/gtest.h>

#include <vineslam_core/serialization/topological_map_parser.h>
#include <vineslam_core/serialization/topological_map_writer.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <string>

namespace vineslam_core
{
namespace
{

class TopologicalMapParserTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_parser_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";
    params_.topological_map_input_file_ = folder_ + "map.xml";
    params_.topological_map_dim_square_size_ = 10.0f;
    // Two nodes of a vineyard map (greenhouse dataset datum), corners as the SLAM computes them (double)
    TopologicalMap map(params_);
    for (uint32_t k = 0; k < 2; ++k)
    {
      Node v;
      v.index_ = k;
      v.center_.x_ = 5.0f + 10.0f * k;
      v.center_.y_ = 5.0f;
      v.center_.lat_ = 41.1652356789 + 0.0000898 * k;
      v.center_.lon_ = -7.5520123456;
      v.rectangle_.resize(4);
      for (int q = 0; q < 4; ++q)
      {
        v.rectangle_[q].x_ = 0.0f;
        v.rectangle_[q].y_ = 0.0f;
        v.rectangle_[q].lat_ = 41.1651457234 + 0.0000898 * k + 0.0000449 * (q % 2);
        v.rectangle_[q].lon_ = -7.5519878412 - 0.0001191 * (q / 2);
      }
      v.rectangle_orientation_ = 0.0;
      nodes_.push_back(v);
      map.graph_vertexes_.push_back(boost::add_vertex(v, map.map_));
    }
    TopologicalMapWriter(params_).write(params_, &map);
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  /** parseFile() on a separate thread, false if it does not return within 5 s */
  bool parseReturns(TopologicalMap& map, bool& result)
  {
    TopologicalMapParser parser(params_);
    auto future = std::async(std::launch::async, [&]() { return parser.parseFile(&map); });
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    {
      return false;  // the test then aborts: the thread cannot be stopped
    }
    result = future.get();
    return true;
  }

  Parameters params_;
  std::string folder_;
  std::vector<Node> nodes_;
};

TEST_F(TopologicalMapParserTest, LatitudesAndLongitudesKeepTheirPrecision)
{
  TopologicalMap map(params_);
  ASSERT_TRUE(TopologicalMapParser(params_).parseFile(&map));
  ASSERT_EQ(map.graph_vertexes_.size(), nodes_.size());
  for (size_t k = 0; k < nodes_.size(); ++k)
  {
    const Node& n = map.map_[map.graph_vertexes_[k]];
    EXPECT_NEAR(n.center_.lat_, nodes_[k].center_.lat_, 5e-9);
    EXPECT_NEAR(n.center_.lon_, nodes_[k].center_.lon_, 5e-9);
    for (int q = 0; q < 4; ++q)
    {
      // Written with 10 significant digits (1e-8 deg ~ 1 mm, half of it at most); a float gives up to ~2e-6 deg (~0.2 m)
      EXPECT_NEAR(n.rectangle_[q].lat_, nodes_[k].rectangle_[q].lat_, 5e-9) << "node " << k << " corner " << q;
      EXPECT_NEAR(n.rectangle_[q].lon_, nodes_[k].rectangle_[q].lon_, 5e-9) << "node " << k << " corner " << q;
    }
  }
}

TEST_F(TopologicalMapParserTest, TruncatedFileIsReportedInsteadOfBlocking)
{
  // Keep the first half of the file (e.g. an interrupted copy to the robot)
  std::ifstream in(params_.topological_map_input_file_);
  const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  in.close();
  std::ofstream(params_.topological_map_input_file_) << content.substr(0, content.size() / 2);

  TopologicalMap map(params_);
  bool result = true;
  ASSERT_TRUE(parseReturns(map, result)) << "parseFile() blocked on a truncated file";
  EXPECT_FALSE(result);
}

TEST_F(TopologicalMapParserTest, MissingFileIsReported)
{
  std::filesystem::remove(params_.topological_map_input_file_);
  TopologicalMap map(params_);
  EXPECT_FALSE(TopologicalMapParser(params_).parseFile(&map));
}

}  // namespace
}  // namespace vineslam_core
