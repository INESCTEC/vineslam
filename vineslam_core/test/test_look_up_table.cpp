/**
 * @file test_look_up_table.cpp
 * @brief The topological map look-up table (TopologicalMap::init) is the same, pixel for pixel, as
 *        the original exhaustive search (every node tested at every point), kept here as the
 *        reference.
 */

#include <gtest/gtest.h>

#include <vineslam_core/data_structures/maps/topological_map.h>

#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <random>
#include <string>

namespace vineslam_core
{
namespace
{

/** Original look-up table of TopologicalMap::init(), every node tested at every point */
cv::Mat referenceLookUpTable(TopologicalMap& map)
{
  float max_x = 0, max_y = 0;
  float min_x = std::numeric_limits<float>::max(), min_y = std::numeric_limits<float>::max();
  for (const auto& v : map.graph_vertexes_)
  {
    const Node& n = map.map_[v];
    min_x = std::min({ min_x, n.rectangle_[0].x_, n.rectangle_[2].x_ });
    max_x = std::max({ max_x, n.rectangle_[0].x_, n.rectangle_[2].x_ });
    min_y = std::min({ min_y, n.rectangle_[0].y_, n.rectangle_[2].y_ });
    max_y = std::max({ max_y, n.rectangle_[0].y_, n.rectangle_[2].y_ });
  }
  const float res = 0.25;
  int size_x = std::abs(max_x - min_x) / res, size_y = std::abs(max_y - min_y) / res;
  cv::Mat img = cv::Mat::ones(cv::Size(size_x, size_y), CV_16UC1);
  float i = static_cast<float>(min_x), j = static_cast<float>(min_y);
  while (i < max_x)
  {
    while (j < max_y)
    {
      int node = -1;
      float min_dist = std::numeric_limits<float>::max();
      bool found_solution = false;
      Point point(i, j, 0);
      for (size_t k = 0; k < map.graph_vertexes_.size(); k++)
      {
        const Node& n = map.map_[map.graph_vertexes_[k]];
        Point center = Point(n.center_.x_, n.center_.y_, 0.);
        float dist = center.distanceXY(point);
        if (dist < min_dist)
        {
          if (n.aligned_rectangle_.size() != 4)
          {
            continue;
          }
          Point aligned_point;
          map.alignPoint(point, center, n.rectangle_orientation_, aligned_point);
          float dist_x = std::fabs(aligned_point.x_ - ((n.aligned_rectangle_[0].x_ + n.aligned_rectangle_[2].x_) / 2.));
          float dist_y = std::fabs(aligned_point.y_ - ((n.aligned_rectangle_[0].y_ + n.aligned_rectangle_[2].y_) / 2.));
          float sx = std::fabs(n.aligned_rectangle_[0].x_ - n.aligned_rectangle_[2].x_);
          float sy = std::fabs(n.aligned_rectangle_[0].y_ - n.aligned_rectangle_[2].y_);
          if (dist_x <= (sx / 2.) && dist_y <= (sy / 2.))
          {
            min_dist = dist;
            node = k;
            found_solution = true;
          }
        }
      }
      if (found_solution)
      {
        int i_img = static_cast<int>((i - min_x) / res);
        int j_img = static_cast<int>((j - min_y) / res);
        if (i_img >= 0 && i_img < img.cols && j_img >= 0 && j_img < img.rows)
        {
          img.at<ushort>(j_img, i_img) = node + 1;
        }
      }
      j += res;
    }
    i += res;
    j = static_cast<float>(min_y);
  }
  return img;
}

class LookUpTable : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char tmpl[] = "/tmp/vineslam_test_lut_XXXXXX";
    ASSERT_NE(mkdtemp(tmpl), nullptr);
    folder_ = std::string(tmpl) + "/";
    Parameters params;
    params.map_output_folder_ = folder_;
    params.grid_map_files_folder_ = folder_;
    map_ = std::make_unique<TopologicalMap>(params);
  }

  void TearDown() override
  {
    std::filesystem::remove_all(folder_);
  }

  /**
   * Grid of nx x ny square nodes of `size` m from (x0, y0), rotated by `angle` about the grid
   * origin, with the centres moved by up to `jitter` m from the square middles (as after the
   * geodetic conversion of corners and centres)
   */
  void grid(int nx, int ny, float x0, float y0, float size, float angle, float jitter)
  {
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> u(-jitter, jitter);
    const float c = std::cos(angle), s = std::sin(angle);
    auto rot = [&](float x, float y) { return std::make_pair(x0 + c * x - s * y, y0 + s * x + c * y); };
    uint32_t index = 0;
    for (int a = 0; a < nx; ++a)
    {
      for (int b = 0; b < ny; ++b)
      {
        Node v;
        v.index_ = index++;
        v.rectangle_.resize(4);
        const float xs[4] = { 0, 0, size, size }, ys[4] = { 0, size, size, 0 };
        for (int q = 0; q < 4; ++q)
        {
          const auto p = rot(a * size + xs[q], b * size + ys[q]);
          v.rectangle_[q].x_ = p.first;
          v.rectangle_[q].y_ = p.second;
        }
        const auto m = rot(a * size + size / 2, b * size + size / 2);
        v.center_.x_ = m.first + u(rng);
        v.center_.y_ = m.second + u(rng);
        v.rectangle_orientation_ = -angle;  // init() adds heading + pi/2
        v.has_file_ = false;
        map_->graph_vertexes_.push_back(boost::add_vertex(v, map_->map_));
      }
    }
    map_->active_nodes_ref_.resize(map_->graph_vertexes_.size());
  }

  void expectSameAsReference()
  {
    const auto t0 = std::chrono::steady_clock::now();
    map_->init(0.0, nullptr, false);
    const double fast = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const cv::Mat table = cv::imread(folder_ + "look_up_table.png", -1);
    const auto t1 = std::chrono::steady_clock::now();
    const cv::Mat reference = referenceLookUpTable(*map_);
    const double slow = std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
    std::printf("%zu nodes, %d x %d table: %.3f s (exhaustive search %.2f s)\n", map_->graph_vertexes_.size(), table.cols, table.rows, fast, slow);
    ASSERT_FALSE(table.empty());
    ASSERT_EQ(table.size(), reference.size());
    ASSERT_EQ(table.type(), reference.type());
    EXPECT_EQ(cv::countNonZero(table != reference), 0);
  }

  std::string folder_;
  std::unique_ptr<TopologicalMap> map_;
};

TEST_F(LookUpTable, AxisAlignedGridAtNonRoundCoordinates)
{
  grid(12, 20, -60.37f, -101.11f, 10.0f, 0.0f, 0.0f);
  expectSameAsReference();
}

TEST_F(LookUpTable, RotatedGridWithCentresOffTheMiddles)
{
  grid(10, 14, 33.9f, -71.3f, 10.0f, 0.12f, 0.3f);
  expectSameAsReference();
}

TEST_F(LookUpTable, SmallSquaresAndAStripGrid)
{
  grid(60, 2, -5.13f, 2.71f, 5.0f, -0.05f, 0.1f);
  expectSameAsReference();
}

}  // namespace
}  // namespace vineslam_core
