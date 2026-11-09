/**
 * @file occupancy_map.h
 * @brief 3D multi-layer occupancy grid map implementation for SLAM applications
 */

#pragma once

#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/params.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
#include <map>
#include <set>

namespace vineslam_core
{

/**
 * @brief Collection of static routines to insert features into containers.
 *
 * Provides type-specific insertion routines for:
 * - Corner features (into a std::vector<Corner>)
 * - Planar features (into a std::vector<Planar>)
 */
struct CellRoutines
{
  /**
   * @brief Insert a corner feature into the corner features vector.
   * @param l_feature Corner feature to insert
   * @param corner_features Pointer to the vector storing corner features
   */
  static void insert(const Corner& l_feature, std::vector<Corner>* corner_features)
  {
    corner_features->push_back(l_feature);
  }

  /**
   * @brief Insert a planar feature into the planar features vector.
   * @param l_feature Planar feature to insert
   * @param planar_features Pointer to the vector storing planar features
   */
  static void insert(const Planar& l_feature, std::vector<Planar>* planar_features)
  {
    planar_features->push_back(l_feature);
  }
};

/**
 * @brief Data container for a single grid cell
 *
 * Contains pointers to various feature collections stored in the cell.
 * Uses pointer-based storage to minimize memory footprint for empty cells.
 */
struct CellData
{
  /// @brief Corner features stored in this cell
  std::vector<Corner>* corner_features_{ nullptr };

  /// @brief Planar features stored in this cell
  std::vector<Planar>* planar_features_{ nullptr };

  /// @brief Ground Plane features stored in this cell
  std::vector<Point>* ground_plane_features_{ nullptr };

  /// @brief Candidate corner features (pending validation)
  std::vector<Corner>* candidate_corner_features_{ nullptr };

  /// @brief Candidate planar features (pending validation)
  std::vector<Planar>* candidate_planar_features_{ nullptr };

  /// @brief Candidate ground plane features (pending validation)
  std::vector<Point>* candidate_ground_plane_features_{ nullptr };

  /// @brief Occupancy flag for this cell
  bool* is_occupied_{ nullptr };
};

/**
 * @brief Single cell in the occupancy grid
 *
 * Uses pointer-based design: only 64 bits per empty cell vs 6*64 bits
 * if all members were directly included.
 */
struct Cell
{
  /// @brief Pointer to cell data (null for empty cells)
  CellData* data{ nullptr };
};

/**
 * @brief Single layer of a 2D occupancy grid map
 *
 * Manages a 2D grid of cells containing Corner and Planar features.
 * Provides efficient access methods and spatial queries.
 */
class MapLayer
{
public:
  /**
   * @brief Default constructor
   */
  MapLayer() = default;

  /**
   * @brief Destructor - deallocates all memory
   */
  ~MapLayer();

  /**
   * @brief Parameterized constructor
   * @param params SLAM parameters containing map configuration
   * @param origin_offset Origin offset for the map coordinate system
   */
  MapLayer(const Parameters& params, const Pose& origin_offset);

  /**
   * @brief Copy constructor
   * @param grid_map Source MapLayer to copy from
   */
  explicit MapLayer(const MapLayer& grid_map);

  /**
   * @brief Assignment operator
   * @param grid_map Source MapLayer to assign from
   * @return Reference to this MapLayer
   */
  MapLayer& operator=(const MapLayer& grid_map);

  /**
   * @brief Access cell by grid coordinates
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @return Reference to the cell at (i,j)
   */
  Cell& operator()(int i, int j);

  /**
   * @brief Access cell by world coordinates
   * @param i World x-coordinate
   * @param j World y-coordinate
   * @return Reference to the cell containing point (i,j)
   */
  Cell& operator()(float i, float j);

  /**
   * @brief Check if grid coordinates are within bounds
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @throws const char* Exception message if out of bounds
   */
  void check(const int& i, const int& j);

  /**
   * @brief Check if world coordinates are within map bounds
   * @param i World x-coordinate
   * @param j World y-coordinate
   * @return True if point is inside map, false otherwise
   */
  bool isInside(const float& i, const float& j);

  /**
   * @brief Grid index of a coordinate (same rounding as operator()(float, float))
   * @param coordinate Coordinate in the layer frame [m]
   * @return Global grid index along that axis
   */
  int gridIndex(float coordinate) const
  {
    return static_cast<int>(std::round(coordinate / resolution_ + .49));
  }

  /**
   * @brief Read-only access to the data of a cell by global grid indexes, without copies
   * @return nullptr if the indexes are outside the layer or the cell is empty
   */
  const CellData* cellData(int i, int j) const;

  /// @brief Iterator type for cell traversal
  typedef std::vector<Cell>::iterator iterator;

  /**
   * @brief Get iterator to first cell
   * @return Iterator pointing to first cell
   */
  iterator begin()
  {
    return cell_vec_.begin();
  }

  /**
   * @brief Get iterator to end of cells
   * @return Iterator pointing past last cell
   */
  iterator end()
  {
    return cell_vec_.end();
  }

  /**
   * @brief Insert corner feature at specific grid coordinates
   * @param l_feature Corner feature to insert
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @return True if insertion successful
   */
  bool insert(const Corner& l_feature, const int& i, const int& j);

  /**
   * @brief Direct insert corner feature at grid coordinates (bypasses validation)
   * @param l_feature Corner feature to insert
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @return True if insertion successful
   */
  bool directInsert(const Corner& l_feature, const int& i, const int& j);

  /**
   * @brief Insert corner feature at its world coordinates
   * @param l_feature Corner feature to insert
   * @return True if insertion successful
   */
  bool insert(const Corner& l_feature);

  /**
   * @brief Direct insert corner feature at its world coordinates
   * @param l_feature Corner feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Corner& l_feature);

  /**
   * @brief Insert planar feature at specific grid coordinates
   * @param l_feature Planar feature to insert
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @return True if insertion successful
   */
  bool insert(const Planar& l_feature, const int& i, const int& j);

  /**
   * @brief Direct insert planar feature at grid coordinates
   * @param l_feature Planar feature to insert
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @return True if insertion successful
   */
  bool directInsert(const Planar& l_feature, const int& i, const int& j);

  /**
   * @brief Insert planar feature at its world coordinates
   * @param l_feature Planar feature to insert
   * @return True if insertion successful
   */
  bool insert(const Planar& l_feature);

  /**
   * @brief Direct insert planar feature at its world coordinates
   * @param l_feature Planar feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Planar& l_feature);

  /**
   * @brief Insert ground plane feature at specific grid coordinates
   * @param l_feature Ground Plane feature to insert
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @return True if insertion successful
   */
  bool insert(const Point& l_feature, const int& i, const int& j);

  /**
   * @brief Direct insert ground plane feature at grid coordinates
   * @param l_feature Ground Plane feature to insert
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @return True if insertion successful
   */
  bool directInsert(const Point& l_feature, const int& i, const int& j);

  /**
   * @brief Insert ground plane feature at its world coordinates
   * @param l_feature Ground Plane feature to insert
   * @return True if insertion successful
   */
  bool insert(const Point& l_feature);

  /**
   * @brief Direct insert ground plane feature at its world coordinates
   * @param l_feature Ground Plane feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Point& l_feature);
  /**
   * @brief Update corner feature location
   * @param old_corner Previous corner position
   * @param new_corner Updated corner position
   * @return True if update successful
   */
  bool update(const Corner& old_corner, const Corner& new_corner);

  /**
   * @brief Update planar feature location
   * @param old_planar Previous planar position
   * @param new_planar Updated planar position
   * @return True if update successful
   */
  bool update(const Planar& old_planar, const Planar& new_planar);

  /**
   * @brief Update ground plane feature location
   * @param old_ground_point Previous planar position
   * @param new_ground_point Updated planar position
   * @return True if update successful
   */
  bool update(const Point& old_ground_point, const Point& new_ground_point);

  /**
   * @brief Downsample corner features to reduce map density
   */
  void downsampleCorners();

  /**
   * @brief Downsample planar features to reduce map density
   */
  void downsamplePlanars();

  /**
   * @brief Downsample ground plane features to reduce map density
   */
  void downsampleGroundPoints();

  /**
   * @brief Get adjacent cells around a grid position
   * @param i Grid x-coordinate
   * @param j Grid y-coordinate
   * @param layers Number of layers of adjacent cells to retrieve
   * @param adjacent Output vector of adjacent cells
   * @return True if successful
   */
  bool getAdjacent(const int& i, const int& j, const int& layers, std::vector<Cell>& adjacent);

  /**
   * @brief Get adjacent cells around a world position
   * @param i World x-coordinate
   * @param j World y-coordinate
   * @param layers Number of layers of adjacent cells to retrieve
   * @param adjacent Output vector of adjacent cells
   * @return True if successful
   */
  bool getAdjacent(const float& i, const float& j, const int& layers, std::vector<Cell>& adjacent);

  /**
   * @brief Find nearest corner feature considering adjacent cells
   * @param input Query corner feature
   * @param nearest Output nearest corner feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Corner& input, Corner& nearest, float& sdist);

  /**
   * @brief Find nearest planar feature considering adjacent cells
   * @param input Query planar feature
   * @param nearest Output nearest planar feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Planar& input, Planar& nearest, float& sdist);

  /**
   * @brief Find nearest ground plane feature considering adjacent cells
   * @param input Query ground plane feature
   * @param nearest Output nearest ground plane feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Point& input, Point& nearest, float& sdist);

  /**
   * @brief Deallocate all map memory
   */
  void deallocateAllMem();

  /**
   * @brief Get all corner features in the layer
   * @return Vector containing all corner features
   */
  std::vector<Corner> getCorners() const;

  /**
   * @brief Get all planar features in the layer
   * @return Vector containing all planar features
   */
  std::vector<Planar> getPlanars() const;

  /**
   * @brief Get all ground plane features in the layer
   * @return Vector containing all ground plane features
   */
  std::vector<Point> getGroundPoints() const;

  /**
   * @brief Check if map layer is empty
   * @return True if no features stored in layer
   */
  bool empty() const;

  /**
   * @brief Clear all features from the map layer
   * @warning This operation is computationally expensive
   */
  void clear();

  /// @brief Number of corner features in the layer
  int n_corner_features_{};

  /// @brief Number of planar features in the layer
  int n_planar_features_{};

  /// @brief Number of ground plane features in the layer
  int n_ground_plane_features_{};

  /// @brief Minimum observations required to add planar feature
  uint32_t min_planar_obsvs_;

  /// @brief Minimum observations required to add corner feature
  uint32_t min_corner_obsvs_;

  /// @brief Minimum observations required to add ground plane feature
  uint32_t min_ground_plane_obsvs_;

  /// @brief Map origin point
  Point origin_;

  /// @brief Grid resolution (meters per cell)
  float resolution_;

  /// @brief Map width (meters)
  float width_;

  /// @brief Map length (meters)
  float lenght_;

private:
  /// @brief Vector storing all grid cells
  std::vector<Cell> cell_vec_;

  /// @brief Set of cell indices containing corner features
  std::set<int> corner_set_;

  /// @brief Set of cell indices containing planar features
  std::set<int> planar_set_;

  /// @brief Set of cell indices containing planar features
  std::set<int> ground_plane_set_;
};

/**
 * @brief 3D multi-layer occupancy grid map
 *
 * Manages multiple 2D MapLayers stacked vertically to create a 3D map.
 * Provides efficient 3D spatial queries and feature management.
 */
class OccupancyMap
{
public:
  /**
   * @brief Constructor for 3D occupancy map
   * @param params SLAM parameters containing map configuration
   * @param origin_offset Origin offset for map coordinate system
   * @param min_planar_obsvs Minimum observations for planar features
   * @param min_corner_obsvs Minimum observations for corner features
   */
  OccupancyMap(const Parameters& params, const Pose& origin_offset, const uint32_t& min_planar_obsvs, const uint32_t& min_corner_obsvs, const uint32_t& min_ground_obsvs);

  /**
   * @brief Destructor
   */
  ~OccupancyMap();

  /**
   * @brief Copy constructor
   * @param grid_map Source OccupancyMap to copy from
   */
  OccupancyMap(const OccupancyMap& grid_map);

  /**
   * @brief Access map layer at specific z-height
   * @param z Z-coordinate (height)
   * @return Reference to map layer at height z
   */
  MapLayer& operator()(float z);

  /**
   * @brief Access cell at 3D coordinates
   * @param x World x-coordinate
   * @param y World y-coordinate
   * @param z World z-coordinate
   * @return Reference to cell at (x,y,z)
   */
  Cell& operator()(float x, float y, float z);

  /**
   * @brief Check if 3D point is within map bounds
   * @param x World x-coordinate
   * @param y World y-coordinate
   * @param z World z-coordinate
   * @return True if point is inside map bounds
   */
  bool isInside(const float& x, const float& y, const float& z);

  /**
   * @brief Visit the non-empty cells around a point, without copies
   *
   * Cells within +-radius_cells in x, y and z (radius 0: only the cell containing the point).
   * Points above or below the map height have no cells.
   *
   * @param x, y, z Point in the map (node) frame [m]
   * @param radius_cells Neighbourhood radius in cells
   * @param visit Called as visit(const CellData&) for each non-empty cell; return false to stop
   * @return false if the visit was stopped
   */
  template <typename Visitor>
  bool forEachCellNear(float x, float y, float z, int radius_cells, Visitor&& visit) const
  {
    int layer;
    if (!getLayerNumber(z, layer))
    {
      return true;
    }
    for (int l = std::max(layer - radius_cells, zmin_); l <= std::min(layer + radius_cells, zmax_); ++l)
    {
      const auto it = layers_map_.find(l);
      if (it == layers_map_.end())
      {
        continue;
      }
      const int ci = it->second.gridIndex(x);
      const int cj = it->second.gridIndex(y);
      for (int j = cj - radius_cells; j <= cj + radius_cells; ++j)
      {
        for (int i = ci - radius_cells; i <= ci + radius_cells; ++i)
        {
          const CellData* data = it->second.cellData(i, j);
          if (data != nullptr && !visit(*data))
          {
            return false;
          }
        }
      }
    }
    return true;
  }

  /// @brief Iterator type for layer traversal
  typedef std::map<int, MapLayer>::iterator iterator;

  /**
   * @brief Get iterator to first layer
   * @return Iterator to first layer
   */
  iterator begin()
  {
    return layers_map_.begin();
  }

  /**
   * @brief Get iterator to end of layers
   * @return Iterator past last layer
   */
  iterator end()
  {
    return layers_map_.end();
  }

  /**
   * @brief Get all corner features in the occupancy map
   * @return Vector containing all corner features
   */
  std::vector<Corner> getCorners() const;

  /**
   * @brief Get all planar features in the occupancy map
   * @return Vector containing all planar features
   */
  std::vector<Planar> getPlanars() const;

  /**
   * @brief Get all ground plane features in the occupancy map
   * @return Vector containing all ground plane features
   */
  std::vector<Point> getGroundPoints() const;

  /**
   * @brief Insert corner feature at its 3D location
   * @param l_feature Corner feature to insert
   * @return True if insertion successful
   */
  bool insert(const Corner& l_feature);

  /**
   * @brief Direct insert corner feature (bypasses validation)
   * @param l_feature Corner feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Corner& l_feature);

  /**
   * @brief Insert planar feature at its 3D location
   * @param l_feature Planar feature to insert
   * @return True if insertion successful
   */
  bool insert(const Planar& l_feature);

  /**
   * @brief Direct insert planar feature (bypasses validation)
   * @param l_feature Planar feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Planar& l_feature);

  /**
   * @brief Insert ground plane feature at its 3D location
   * @param l_feature ground plane feature to insert
   * @return True if insertion successful
   */
  bool insert(const Point& l_feature);

  /**
   * @brief Direct insert ground plane feature (bypasses validation)
   * @param l_feature ground plane feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Point& l_feature);

  /**
   * @brief Downsample all corner features in the map
   */
  void downsampleCorners();

  /**
   * @brief Downsample all planar features in the map
   */
  void downsamplePlanars();

  /**
   * @brief Downsample all ground plane features in the map
   */
  void downsampleGroundPoints();

  /**
   * @brief Update corner feature location
   * @param old_corner Previous corner position
   * @param new_corner Updated corner position
   * @return True if update successful
   */
  bool update(const Corner& old_corner, const Corner& new_corner);

  /**
   * @brief Update planar feature location
   * @param old_planar Previous planar position
   * @param new_planar Updated planar position
   * @return True if update successful
   */
  bool update(const Planar& old_planar, const Planar& new_planar);

  /**
   * @brief Update ground plane feature location
   * @param old_ground_point Previous ground plane position
   * @param new_ground_point Updated ground plane position
   * @return True if update successful
   */
  bool update(const Point& old_ground_point, const Point& new_ground_point);

  /**
   * @brief Get adjacent cells around a 3D position
   * @param x World x-coordinate
   * @param y World y-coordinate
   * @param z World z-coordinate
   * @param layers Number of layers of adjacent cells
   * @param adjacent Output vector of adjacent cells
   * @return True if successful
   */
  bool getAdjacent(const float& x, const float& y, const float& z, const int& layers, std::vector<Cell>& adjacent);

  /**
   * @brief Find nearest corner feature in 3D space
   * @param input Query corner feature
   * @param nearest Output nearest corner feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Corner& input, Corner& nearest, float& sdist);

  /**
   * @brief Find nearest planar feature in 3D space
   * @param input Query planar feature
   * @param nearest Output nearest planar feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Planar& input, Planar& nearest, float& sdist);

  /**
   * @brief Find nearest ground plane feature in 3D space
   * @param input Query ground plane feature
   * @param nearest Output nearest ground plane feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Point& input, Point& nearest, float& sdist);

  /**
   * @brief Get layer number from z-coordinate
   * @param z Z-coordinate (height)
   * @param layer_num Output layer number
   * @return True if valid layer found
   */
  bool getLayerNumber(const float& z, int& layer_num) const;

  /**
   * @brief Deallocate all map memory
   */
  void deallocateAllMem();

  /**
   * @brief Get all corner features from all layers
   * @return Vector containing all corner features in the map
   */
  std::vector<Corner> getCorners();

  /**
   * @brief Get all planar features from all layers
   * @return Vector containing all planar features in the map
   */
  std::vector<Planar> getPlanars();

  /**
   * @brief Get all ground plane features from all layers
   * @return Vector containing all ground plane features in the map
   */
  std::vector<Point> getGroundPoints();

  /**
   * @brief Check if entire map is empty
   * @return True if no features in any layer
   */
  bool empty() const;

  /**
   * @brief Clear all features from all layers
   */
  void clear();

  /// @brief Map origin point
  Point origin_;

  /// @brief Map width (meters)
  float width_;

  /// @brief Map length (meters)
  float lenght_;

  /// @brief Map height (meters)
  float height_;

  /// @brief Horizontal grid resolution (meters per cell)
  float resolution_;

  /// @brief Vertical grid resolution (meters per layer)
  float resolution_z_;

  /// @brief Minimum layer index
  int zmin_;

  /// @brief Maximum layer index
  int zmax_;

  /// @brief Global semi-planes detected in the environment
  std::vector<SemiPlane> planes_;

private:
  /// @brief Map storing layers indexed by layer number
  std::map<int, MapLayer> layers_map_;
};

}  // namespace vineslam_core
