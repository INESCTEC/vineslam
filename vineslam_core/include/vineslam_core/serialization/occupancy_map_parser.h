/**
 * @file occupancy_map_parser.h
 * @brief Parser for occupancy grid map XML files.
 */

#pragma once

#include <iostream>
#include <sstream>
#include <fstream>
#include <string>
#include <utility>

#include <vineslam_core/serialization/occupancy_map_writer.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/maps/occupancy_map.h>

namespace vineslam_core
{

/**
 * @brief Class responsible for parsing occupancy grid maps from XML files.
 */
class OccupancyMapParser
{
public:
  /**
   * @brief Construct a OccupancyMapParser with the given parameters.
   * @param params Parameters containing the input file path.
   */
  explicit OccupancyMapParser(const Parameters& params);

  /**
   * @brief Parses the header of the XML file to update parameters.
   * @param params Pointer to Parameters object to update.
   * @return true if the header was parsed successfully, false otherwise.
   */
  bool parseHeader(Parameters* params);

  /**
   * @brief Parses the entire XML file into an OccupancyMap.
   * @param grid_map Pointer to the OccupancyMap to populate.
   * @return true if the file was parsed successfully, false otherwise.
   */
  bool parseFile(OccupancyMap* grid_map);

private:
  /**
   * @brief Returns an opening XML tag.
   * @param m_tag Name of the XML tag.
   * @return Formatted opening tag string.
   */
  static std::string openTag(const std::string& m_tag);

  /**
   * @brief Returns a closing XML tag.
   * @param m_tag Name of the XML tag.
   * @return Formatted closing tag string.
   */
  static std::string closeTag(const std::string& m_tag);

  /**
   * @brief Extracts the XML tag from a line.
   * @param line XML line.
   * @return The tag including angle brackets.
   */
  static std::string getTag(const std::string& line);

  /**
   * @brief Extracts a float value from an XML line.
   * @param line XML line.
   * @return Parsed float value.
   */
  static float getFloat(const std::string& line);

  /**
   * @brief Extracts an integer value from an XML line.
   * @param line XML line.
   * @return Parsed integer value.
   */
  static int getInt(const std::string& line);

  /**
   * @brief Extracts a string value from an XML line.
   * @param line XML line.
   * @return Parsed string value.
   */
  static std::string getString(const std::string& line);

  /// Path to the input XML file
  std::string file_path_;
};

}  // namespace vineslam_core
