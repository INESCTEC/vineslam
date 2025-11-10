/**
 * @file topological_map_writer.h
 * @brief Writer for TopologicalMap XML files.
 */

#pragma once

#include <iostream>
#include <fstream>
#include <string>

#include <vineslam_core/data_structures/maps/topological_map.h>
#include <vineslam_core/serialization/occupancy_map_writer.h>
#include <vineslam_core/params.h>

namespace vineslam_core
{

/**
 * @brief Class responsible for writing a TopologicalMap to an XML file.
 */
class TopologicalMapWriter
{
public:
  /**
   * @brief Construct a writer with given parameters.
   * @param params Parameters containing the output file path.
   */
  explicit TopologicalMapWriter(const Parameters& params);

  /**
   * @brief Writes the given TopologicalMap to an XML file.
   * @param params Parameters with output path settings.
   * @param topological_map Pointer to the map to write.
   */
  void write(const Parameters& params, TopologicalMap* topological_map);

private:
  /**
   * @brief Returns an opening XML tag.
   * @param tag Name of the XML tag.
   * @return Formatted opening tag.
   */
  std::string open(const std::string& tag);

  /**
   * @brief Returns a closing XML tag.
   * @param tag Name of the XML tag.
   * @return Formatted closing tag.
   */
  std::string close(const std::string& tag);

  /// Path to the output XML file
  std::string file_path_;

  // XML tag constants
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
};

}  // namespace vineslam_core
