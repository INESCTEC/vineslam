/**
 * @file topological_map_parser.h
 * @brief Parser for writing and reading topological maps as XML files.
 */

#pragma once

#include <iostream>
#include <fstream>
#include <string>
#include <ctime>

#include <vineslam_core/data_structures/maps/topological_map.h>
#include <vineslam_core/serialization/occupancy_map_writer.h>
#include <vineslam_core/params.h>

namespace vineslam_core
{

/**
 * @brief Class for parsing TopologicalMap objects to/from XML files.
 */
class TopologicalMapParser
{
public:
  /**
   * @brief Construct a parser with given parameters.
   * @param params Parameters object containing configuration.
   */
  explicit TopologicalMapParser(const Parameters& params);

  /**
   * @brief Parse a TopologicalMap and write it to a XML file.
   * @param topological_map Pointer to the map to parse.
   * @return True if file was successfully written.
   */
  bool parseFile(TopologicalMap* topological_map);

  // XML tag definitions
  const std::string s_header_{ "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" };
  const std::string s_map_file_{ "map" };
  const std::string s_tab_{ "   " };
  const std::string s_endl_{ "\n" };
  const std::string s_vertex_{ "vertex" };
  const std::string s_index_{ "index" };
  const std::string s_circle_{ "circle" };
  const std::string s_lat_{ "lat" };
  const std::string s_lon_{ "lon" };
  const std::string s_x_{ "x" };
  const std::string s_y_{ "y" };
  const std::string s_radius_{ "radius" };
  const std::string s_rectangle_{ "rectangle" };
  const std::string s_rotated_rectangle_{ "rotated_rectangle" };
  const std::string s_x1_{ "x1" };
  const std::string s_y1_{ "y1" };
  const std::string s_x2_{ "x2" };
  const std::string s_y2_{ "y2" };
  const std::string s_lat_1_{ "lat_1" };
  const std::string s_lon_1_{ "lon_1" };
  const std::string s_lat_2_{ "lat_2" };
  const std::string s_lon_2_{ "lon_2" };
  const std::string s_rotated_x1_{ "rotated_x1" };
  const std::string s_rotated_y1_{ "rotated_y1" };
  const std::string s_rotated_x2_{ "rotated_x2" };
  const std::string s_rotated_y2_{ "rotated_y2" };
  const std::string s_rotated_x3_{ "rotated_x3" };
  const std::string s_rotated_y3_{ "rotated_y3" };
  const std::string s_rotated_x4_{ "rotated_x4" };
  const std::string s_rotated_y4_{ "rotated_y4" };
  const std::string s_rotated_lat_1_{ "rotated_lat_1" };
  const std::string s_rotated_lon_1_{ "rotated_lon_1" };
  const std::string s_rotated_lat_2_{ "rotated_lat_2" };
  const std::string s_rotated_lon_2_{ "rotated_lon_2" };
  const std::string s_rotated_lat_3_{ "rotated_lat_3" };
  const std::string s_rotated_lon_3_{ "rotated_lon_3" };
  const std::string s_rotated_lat_4_{ "rotated_lat_4" };
  const std::string s_rotated_lon_4_{ "rotated_lon_4" };
  const std::string s_rotated_angle_{ "rotated_angle" };
  const std::string s_edges_{ "edges" };
  const std::string s_edge_{ "edge" };
  const std::string s_v1_{ "v1" };
  const std::string s_v2_{ "v2" };

private:
  /**
   * @brief Create an opening XML tag from a string.
   */
  static std::string openTag(const std::string& m_tag);

  /**
   * @brief Create a closing XML tag from a string.
   */
  static std::string closeTag(const std::string& m_tag);

  /**
   * @brief Extract the tag name from a line.
   */
  static std::string getTag(const std::string& line);

  /**
   * @brief Extract a float value from a line.
   */
  static float getFloat(const std::string& line);

  /**
   * @brief Extract a double value from a line (latitudes / longitudes: a float loses ~0.4 m)
   */
  static double getDouble(const std::string& line);

  /**
   * @brief Extract an integer value from a line.
   */
  static int getInt(const std::string& line);

  /**
   * @brief Extract a string value from a line.
   */
  static std::string getString(const std::string& line);

  // File path from parameters
  std::string file_path_;
};

}  // namespace vineslam_core
