/**
 * @file localization_mapping_interface.h
 * @brief Interface between localization and mapping modules for VINESLAM.
 *
 * Provides structures and functions to convert the topological map into a double pointer array,
 * manage node allocation, update cell states, and access lookup tables for fast particle filter operations.
 */

#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <vector>

#include <vineslam_core/data_structures/maps/occupancy_map.h>
#include <vineslam_core/data_structures/features/feature.h>

#include <opencv2/core.hpp>

namespace vineslam_core
{

/**
 * @brief Lookup table for direct topological node indexing.
 *
 * This structure holds information required to map 3D coordinates directly to topological nodes.
 */
struct LookUpTable
{
  uint32_t* look_up_table_;    ///< Pointer to lookup table array
  int look_up_table_size_;     ///< Size of the lookup table
  int look_up_table_cols_;     ///< Number of columns in the lookup table
  float look_up_table_res_;    ///< Resolution of the lookup table
  float look_up_table_min_x_;  ///< Minimum x-coordinate covered by the lookup table
  float look_up_table_min_y_;  ///< Minimum y-coordinate covered by the lookup table
};

/**
 * @brief Interface for mapping and localization modules.
 *
 * Converts the topological map into a double pointer array for GPU processing,
 * manages node allocation/deallocation, updates cells, and provides lookup table access.
 */
class LocalizationMappingInterface
{
public:
  /**
   * @brief Constructor
   * @param number_of_nodes Number of nodes in the topological map
   */
  LocalizationMappingInterface(const int& number_of_nodes);

  /**
   * @brief Allocate a node with corner features.
   */
  void allocateNode(const int& node_number, const std::vector<Corner>& corners, const float& cx, const float& cy, const float& angle, OccupancyMap* map);

  /**
   * @brief Allocate a node with planar features.
   */
  void allocateNode(const int& node_number, const std::vector<Planar>& planars, const float& cx, const float& cy, const float& angle, OccupancyMap* map);

  /**
   * @brief Allocate a node with both corner and planar features.
   */
  void allocateNode(const int& node_number, const std::vector<Corner>& corners, const std::vector<Planar>& planars, const float& cx, const float& cy, const float& angle, OccupancyMap* map);

  /**
   * @brief Allocate an empty node (no features).
   */
  void allocateNode(const int& node_number, const float& cx, const float& cy, const float& angle, OccupancyMap* map);

  /**
   * @brief Deallocate a node and free its resources.
   */
  void deallocateNode(const int& node_number, OccupancyMap* map);

  /**
   * @brief Update a single cell in the node for a corner feature.
   * @return true if update succeeded
   */
  bool updateCell(const int& node_number, const uint8_t& val, const Corner& corner, OccupancyMap* map);

  /**
   * @brief Update a single cell in the node for a planar feature.
   * @return true if update succeeded
   */
  bool updateCell(const int& node_number, const uint8_t& val, const Planar& planar, OccupancyMap* map);

  /**
   * @brief Get the occupancy state of a cell for a corner feature.
   */
  uint8_t getCellState(const int& node_number, const Corner& corner, OccupancyMap* map);

  /**
   * @brief Get the occupancy state of a cell for a planar feature.
   */
  uint8_t getCellState(const int& node_number, const Planar& planar, OccupancyMap* map);

  /**
   * @brief Set the lookup table for direct node indexing from 3D coordinates.
   */
  void setLookUpTable(const cv::Mat& look_up_table_img, const float& look_up_table_min_x, const float& look_up_table_min_y, const float& look_up_table_res);

  /**
   * @brief Print a report of the map and node information.
   */
  void printReport();

  /// @brief Double pointer array storing nodes' occupancy data
  uint8_t** array_;

  /// @brief Sizes of each submap/node
  uint32_t* sizes_;

  /// @brief Array storing nodes' center, resolution, and other info (10 floats per node)
  float* info_;

  /// @brief Number of nodes in the topological map
  int number_of_nodes_;

  /// @brief Lookup table for fast node indexing
  LookUpTable look_up_table_data_;

private:
  /**
   * @brief Flatten a 3D coordinate to a 1D array index.
   */
  int to1D(const float& x, const float& y, const float& z, const float& origin_x, const float& origin_y, const float& origin_z, const float& resolution, const float& resolution_z, const float& width, const float& length);

  /**
   * @brief Set the bit at position `pos` in a byte.
   */
  void setBit(const int& pos, const uint8_t& val, uint8_t& byte);

  /**
   * @brief Get the bit at position `pos` from a byte.
   */
  void getBit(const int& pos, uint8_t& val, const uint8_t& byte);
};

}  // namespace vineslam_core
