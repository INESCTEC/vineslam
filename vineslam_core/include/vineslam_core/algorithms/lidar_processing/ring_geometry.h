/**
 * @file ring_geometry.h
 * @brief Laser ring geometry measured from the clouds (lidar.ring_source)
 *
 * The range image used by the feature extraction has one row per laser ring, ordered by elevation
 * from the bottom. With lidar.ring_source "elevation" (v2) the row comes from the point elevation
 * and fixed per-model parameters, which breaks for sensors whose rings are not uniform or differ
 * from the assumed model. Here the ring of each point comes from the cloud (its "ring" field, or
 * its row in an organized cloud) and the ring elevations are measured on the first scans, so that
 * the rows are ordered by the real elevations whatever the sensor.
 */

#pragma once

#include <vineslam_core/data_structures/geometry/point.h>

#include <cstdint>
#include <string>
#include <vector>

namespace vineslam_core
{

/** @brief Where the ring of each point comes from */
enum class RingSource : uint8_t
{
  ELEVATION = 0,  ///< From the point elevation and the per-model parameters (v2)
  FIELD = 1,      ///< From the cloud's "ring" field
  ORGANIZED = 2,  ///< From the row of an organized cloud (height > 1)
};

/**
 * @brief Resolves lidar.ring_source ("elevation" | "field" | "organized" | "auto") for one cloud
 * @param requested Parameter value; "auto" picks FIELD, else ORGANIZED, else ELEVATION
 * @param ok Output: false if the requested source is not available in this cloud (ELEVATION returned)
 */
RingSource resolveRingSource(const std::string& requested, bool has_ring_field, uint32_t cloud_height, bool& ok);

/** @brief How the points of an organized cloud are laid out in memory */
enum class OrganizedLayout : uint8_t
{
  RING_SLOWEST = 0,  ///< ring = index / points_per_ring (one ring after the other, e.g. Ouster)
  RING_FASTEST = 1,  ///< ring = index % rings (all rings of one firing, then the next, e.g. Robosense, Velodyne)
};

/**
 * @brief Detects the layout of an organized cloud from the data: the one whose rings have the
 *        smallest elevation spread (a ring has a constant elevation in the sensor frame)
 * @param points All points of the cloud in memory order (invalid ones as NaN), size rings x columns
 * @param rings Number of rings (the smaller cloud dimension)
 * @param spread_slowest, spread_fastest Output: median within-ring elevation spread of each hypothesis [rad]
 */
OrganizedLayout detectOrganizedLayout(const std::vector<Point>& points, int rings, float& spread_slowest, float& spread_fastest);

/** @brief Ring of point index of an organized cloud */
inline int organizedRing(size_t index, size_t total, int rings, OrganizedLayout layout)
{
  return layout == OrganizedLayout::RING_FASTEST ? static_cast<int>(index % static_cast<size_t>(rings)) : static_cast<int>(index / (total / static_cast<size_t>(rings)));
}

/** @brief Ring layout of a sensor: image row of every ring, ordered by elevation */
struct RingGeometry
{
  int rings_ = 0;                  ///< Number of rings (image rows)
  std::vector<int> ring_to_row_;   ///< Image row of each ring (row 0 = lowest elevation); -1 = ring never seen
  std::vector<float> elevations_;  ///< Elevation of each image row [rad], ascending
  int ground_rows_ = 0;            ///< Rows below the ground elevation threshold (ground candidates)
  float ang_res_y_ = 0.0f;         ///< Mean vertical spacing between rows [rad]
};

/**
 * @class RingCalibrator
 * @brief Measures the elevation of every ring on the first scans
 */
class RingCalibrator
{
public:
  /** @param scans Scans to accumulate before the geometry is ready */
  explicit RingCalibrator(int scans = 5);

  /**
   * @brief Adds one scan
   * @param rings Ring of every point (same size as points); negative = unknown, ignored
   */
  void add(const std::vector<Point>& points, const std::vector<int>& rings);

  bool ready() const
  {
    return scans_added_ >= scans_required_;
  }

  /**
   * @brief Rows ordered by the median elevation of each ring
   * @param ground_max_elevation Rows below this elevation are ground candidates [rad]
   */
  RingGeometry geometry(float ground_max_elevation) const;

private:
  int scans_required_;
  int scans_added_ = 0;
  std::vector<std::vector<float>> samples_;  ///< Elevation samples per ring (subsampled)
};

}  // namespace vineslam_core
