/**
 * @file map_2d_writer.h
 * @brief Writes a Map2D in the ROS map_server format: map.yaml + map.pgm (trinary)
 *
 * map.pgm: binary PGM (P5), row 0 = max y; free 254, occupied 0, unknown 205 (the values the
 * map_server's map_saver writes, read back as free / occupied / unknown with the thresholds below).
 * map.yaml: image, mode trinary, resolution, origin [x, y, 0] (lower-left corner of the image),
 * negate, occupied_thresh, free_thresh and, when the map frame is the ENU frame of a GNSS datum,
 * datum_latitude / datum_longitude / datum_altitude (extra keys: the map_server ignores them; the
 * DSS web app uses them to place the map on the satellite view and to give map missions a datum).
 */

#pragma once

#include <vineslam_core/algorithms/mapping/map_2d.h>

#include <string>

namespace vineslam_core
{

struct Map2DDatum
{
  bool valid_ = false;      ///< The map frame is ENU at this datum
  double latitude_ = 0.0;   ///< [deg]
  double longitude_ = 0.0;  ///< [deg]
  double altitude_ = 0.0;   ///< [m]
};

/**
 * @brief Writes <folder>/map.yaml and <folder>/map.pgm (folder created if needed). Each file is
 *        written to a temporary name and renamed, so a reader never sees a half-written file
 * @param error Why it failed
 */
bool writeMap2D(const std::string& folder, const Map2D& map, const Map2DDatum& datum, std::string* error);

}  // namespace vineslam_core
