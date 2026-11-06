/**
 * @file map_2d.h
 * @brief 2D map of the SLAM map (free / occupied / unknown cells), for viewing and planning missions
 *        on it (e.g. the DSS web app, which reads the ROS map_server map.yaml + image)
 *
 * Built from the keyframe scans at their final poses (map frame), in two passes:
 *  1. ground: the ground points of every keyframe give each cell's ground height (mean) and mark it
 *     free; the keyframe positions mark a disc around the robot free (it drove there);
 *  2. obstacles: the other points (scan-to-map corners, surfaces and outliers, particle filter
 *     features) mark a cell occupied when they are between obstacle_min_height and
 *     obstacle_max_height above the local ground: the cell's own ground height or, without ground
 *     points in the cell, the mean of the ground cells within ground_search_radius. Relative to
 *     the local ground, not to a fixed z, so that slopes do not turn into obstacles. Points with no
 *     ground within that radius are left out (far trees and walls seen across the field).
 *
 * The grid covers the ground and trajectory cells only. Cell (col, row) of the image (row 0 = max y)
 * covers x in [origin_x + col * res, origin_x + (col + 1) * res), y likewise from the bottom row.
 */

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace vineslam_core
{

struct Map2DConfig
{
  float resolution_ = 0.1f;           ///< Cell size [m]
  float obstacle_min_height_ = 0.3f;  ///< Obstacle band above the local ground [m]
  float obstacle_max_height_ = 2.0f;
  float ground_search_radius_ = 1.0f;    ///< Local ground of a cell without ground points [m]
  uint32_t min_obstacle_points_ = 1;     ///< Points in the band for a cell to be occupied
  float trajectory_free_radius_ = 0.5f;  ///< Free disc around each keyframe position [m]
};

enum class Map2DCell : uint8_t
{
  UNKNOWN = 0,
  FREE = 1,
  OCCUPIED = 2
};

struct Map2D
{
  float resolution_ = 0.0f;  ///< [m]
  double origin_x_ = 0.0;    ///< Lower-left corner of the image, map frame [m]
  double origin_y_ = 0.0;
  uint32_t width_ = 0;            ///< Columns
  uint32_t height_ = 0;           ///< Rows
  std::vector<Map2DCell> cells_;  ///< Row-major, row 0 = max y (image order)

  Map2DCell at(uint32_t col, uint32_t row) const
  {
    return cells_[static_cast<size_t>(row) * width_ + col];
  }
};

/**
 * @class Map2DBuilder
 * @brief Two-pass builder: addGround()/addTrajectory(), finishGround(), addObstacleCandidate(), build()
 */
class Map2DBuilder
{
public:
  explicit Map2DBuilder(const Map2DConfig& config);

  /** @brief Pass 1: a ground point, map frame */
  void addGround(const Eigen::Vector3f& p);

  /** @brief Pass 1: a robot (keyframe) position, map frame */
  void addTrajectory(float x, float y);

  /** @brief Ends pass 1: allocates the grid and the local ground. False if pass 1 got nothing */
  bool finishGround();

  /** @brief Pass 2 (after finishGround()): any other point, map frame */
  void addObstacleCandidate(const Eigen::Vector3f& p);

  /** @brief The map (after finishGround()) */
  Map2D build() const;

private:
  struct GroundCell
  {
    double sum_ = 0.0;
    uint32_t count_ = 0;
  };

  static int64_t key(int32_t ix, int32_t iy);
  int32_t index(float v) const;
  void extendBounds(int32_t ix, int32_t iy);

  Map2DConfig config_;

  // Pass 1 (sparse, the bounds are not known yet)
  std::unordered_map<int64_t, GroundCell> ground_;
  std::vector<Eigen::Vector2f> trajectory_;
  bool has_bounds_ = false;
  int32_t min_ix_ = 0, min_iy_ = 0, max_ix_ = 0, max_iy_ = 0;

  // After finishGround(): dense grid, cell (ix - min_ix_, iy - min_iy_), row-major from the bottom
  bool finished_ = false;
  uint32_t width_ = 0, height_ = 0;
  std::vector<float> ground_ref_;  ///< Local ground height [m], NaN = none within the radius
  std::vector<uint8_t> free_;
  std::vector<uint32_t> hits_;
};

/**
 * @brief Builds the 2D map from keyframe scan files (KeyframeCloudStore format, keyframes_<node>.bin)
 * @param files The keyframe scan files (read twice, one at a time: memory bounded by one file)
 * @param poses Final pose of each keyframe (map frame), by keyframe id; keyframes without one are skipped
 * @param error Why it failed (unreadable file, no ground at all)
 */
bool buildMap2DFromKeyframeFiles(const std::vector<std::string>& files, const std::unordered_map<size_t, Eigen::Isometry3f>& poses, const Map2DConfig& config, Map2D& map, std::string* error);

}  // namespace vineslam_core
