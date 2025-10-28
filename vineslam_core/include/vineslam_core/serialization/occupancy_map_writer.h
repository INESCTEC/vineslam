/**
 * @file occupancy_map_writer.h
 * @brief Writes occupancy grid maps and features to XML files.
 */

#pragma once

#include <iostream>
#include <ctime>
#include <fstream>
#include <string>

#include <vineslam_core/data_structures/maps/occupancy_map.h>

/**
 * @brief XML tags used for map serialization.
 */
#define HEADER "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
#define ENDL "\n"
#define TAB "    "
// Map info
#define DATUM "datum"
#define LATITUDE "latitude"
#define LONGITUDE "longitude"
#define ALTITUDE "altitude"
#define HEADING "heading"
#define INFO "info"
#define ORIGIN "origin"
#define WIDTH "width"
#define HEIGHT "height"
#define LENGHT "lenght"
#define RESOLUTION "resolution"
// Map data
#define VALUE "value"
#define CELL "cell"
#define DATA_ "data"
#define X_COORDINATE "x"
#define Y_COORDINATE "y"
#define Z_COORDINATE "z"
// Semantic features
#define SEMANTICF "semantic_features"
#define ID_ "id"
#define LTAG "l"
#define STDX "std_x"
#define STDY "std_y"
#define ANGLE "angle"
#define LABEL "label"
// Corners
#define CORNERF "corner_features"
#define CTAG "c"
#define PLANE "plane"
// Planars
#define PLANARF "planar_features"
#define PTAG "p"
// Planars
#define GROUNDF "ground_features"
#define GTAG "g"
// SURF features
#define SURFF "surf_features"
#define STAG "s"
#define U_ "u"
#define V_ "v"
#define RED "r"
#define GREEN "g"
#define BLUE "b"
#define LAPLACIAN "laplacian"
#define SIGNATURE "signature"
// Planes
#define PLANES "planes"
#define POINTS_ "points"
#define VINESLAM_POINT "point"
#define CENTROID "centroid"
#define EXTREMAS "extremas"
#define EXTREMA "extrema"
#define COEF_A "a"
#define COEF_B "b"
#define COEF_C "c"
#define COEF_D "d"

namespace vineslam_core
{

/**
 * @brief Class responsible for writing occupancy grid maps and features to XML files.
 */
class OccupancyMapWriter
{
public:
  /**
   * @brief Default constructor.
   */
  OccupancyMapWriter();

  /**
   * @brief Constructs OccupancyMapWriter with parameters and timestamp.
   * @param params Parameters containing output file path.
   * @param timestamp Timestamp for naming the file.
   */
  OccupancyMapWriter(const Parameters& params, const std::time_t& timestamp);

  /**
   * @brief Constructs OccupancyMapWriter with parameters and numeric ID.
   * @param params Parameters containing output file path.
   * @param id Numeric ID for naming the file.
   */
  OccupancyMapWriter(const Parameters& params, const uint32_t& id);

  /**
   * @brief Constructs OccupancyMapWriter with parameters and string identifier.
   * @param params Parameters containing output file path.
   * @param str String identifier for naming the file.
   */
  OccupancyMapWriter(const Parameters& params, const std::string& str);

  /**
   * @brief Writes an OccupancyMap to an XML file.
   * @param grid_map Pointer to the OccupancyMap to write.
   * @param params Parameters containing output options.
   */
  void writeToFile(OccupancyMap* grid_map, const Parameters& params);

  /**
   * @brief Returns an opening XML tag for a given name.
   * @param tag Tag name.
   * @return Opening XML tag string.
   */
  static std::string open(const std::string& tag);

  /**
   * @brief Returns a closing XML tag for a given name.
   * @param tag Tag name.
   * @return Closing XML tag string.
   */
  static std::string close(const std::string& tag);

private:
  /// Path to the output XML file
  std::string file_path_;
};

}  // namespace vineslam_core
