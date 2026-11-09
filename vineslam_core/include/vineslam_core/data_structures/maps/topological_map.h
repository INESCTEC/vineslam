/**
 * @file topological_map.h
 * @brief Topological map implementation using graph structure for large-scale SLAM
 */

#pragma once

#include <memory>
#include <mutex>
#include <set>
#include <vector>

#include <vineslam_core/serialization/occupancy_map_parser.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/maps/occupancy_map.h>
#include <vineslam_core/utils/geodetic.h>
#include <vineslam_core/algorithms/localization/map_interface.h>
#include <vineslam_core/params.h>
#include <vineslam_core/algorithms/mapping/node_keyframe_map.h>

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/graph_traits.hpp>
#include <boost/graph/lookup_edge.hpp>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>

namespace vineslam_core
{

/**
 * @brief Vertex representation for place nodes
 */
struct PlaceVertices
{
  /// @brief X coordinate in local frame
  float x_;
  /// @brief Y coordinate in local frame
  float y_;

  /// @brief Longitude in global coordinates
  double lon_;
  /// @brief Latitude in global coordinates
  double lat_;
};

/**
 * @brief Graph vertex with coordinate information
 */
struct Vertex
{
  /// @brief X coordinate in local frame
  float x_;
  /// @brief Y coordinate in local frame
  float y_;

  /// @brief Latitude in global coordinates
  double lat_;
  /// @brief Longitude in global coordinates
  double lon_;
};

/**
 * @brief Graph node containing spatial information and occupancy map
 */
struct Node
{
  /// @brief Unique node index
  uint32_t index_;

  /// @brief Center vertex of the node
  Vertex center_;

  /// @brief Rectangle vertices defining node boundaries
  std::vector<PlaceVertices> rectangle_;

  /// @brief Aligned rectangle vertices
  std::vector<PlaceVertices> aligned_rectangle_;

  /// @brief Orientation angle of the rectangle
  double rectangle_orientation_;

  /// @brief Flag indicating if node has associated file
  bool has_file_;

  /// @brief Pointer to occupancy grid map for this node
  OccupancyMap* grid_map_{ nullptr };

  /// @brief Keyframe map of the node (scan-to-map optimisation), resident with grid_map_ when
  /// TopologicalMap::setLoadKeyframeMaps(true) and the SLAM wrote one for the node
  std::shared_ptr<const NodeKeyframeMap> keyframe_map_;
};

/**
 * @brief Graph edge representation
 */
struct Edge
{
  /// @brief Edge identifier
  int8_t i_;
};

/// @brief Boost graph type definition for topological structure
typedef boost::adjacency_list<boost::listS, boost::vecS, boost::directedS, Node, Edge> Graph;

/// @brief Vertex descriptor type
typedef boost::graph_traits<Graph>::vertex_descriptor vertex_t;

/// @brief Edge descriptor type
typedef boost::graph_traits<Graph>::edge_descriptor edge_t;

/// @brief Adjacency iterator type
typedef boost::graph_traits<Graph>::adjacency_iterator AdjacencyIterator;

/**
 * @brief Topological map for large-scale SLAM applications
 *
 * Manages a graph-based representation where each node contains a local
 * occupancy map. Provides efficient spatial queries and memory management
 * by loading/unloading nodes based on robot location.
 */
class TopologicalMap
{
public:
  /**
   * @brief Constructor
   * @param params SLAM parameters for map configuration
   */
  TopologicalMap(const Parameters& params);

  /**
   * @brief Initialize the topological map
   * @param heading Initial robot heading
   * @param localization_mapping_interface Interface for localization communication
   * @param load_lookup_table_from_file Whether to load lookup table from file
   */
  void init(const double& heading, LocalizationMappingInterface* localization_mapping_interface, bool load_lookup_table_from_file);

  /**
   * @brief Convert polar coordinates to ENU for all vertices
   * @param geodetic_converter Geodetic conversion utility
   */
  void polar2Enu(Geodetic* geodetic_converter);

  /**
   * @brief Get adjacent vertices for a specific vertex
   * @param v Target vertex
   * @param adj_index Output vector of adjacent vertex indices
   */
  void getAdjacentList(vertex_t v, std::vector<uint32_t>* adj_index);

  /**
   * @brief Determine active nodes based on robot pose
   * @param robot_pose Current robot pose
   */
  void getActiveNodes(const Pose& robot_pose);

  /**
   * @brief Allocate memory for a node's occupancy map
   * @param node Target node vertex
   */
  void allocateNodeMap(const vertex_t& node);

  /**
   * @brief Load node's occupancy map from file
   * @param node Target node vertex
   * @return True if successfully loaded from file
   */
  bool allocateNodeMapFromFile(const vertex_t& node);

  /**
   * @brief Allocate nodes based on robot pose and LiDAR observations
   * @param robot_pose Current robot pose
   * @param points Observed LiDAR points
   */
  void allocateNodes(const Pose& robot_pose, const std::vector<Point>& points);

  /**
   * @brief Allocate nodes based on robot pose and LiDAR planar feature observations
   * @param robot_pose Current robot pose
   * @param points Observed LiDAR planar features
   */
  void allocateNodes(const Pose& robot_pose, const std::vector<Planar>& points);

  /**
   * @brief Deactivate nodes that are no longer needed
   * @param robot_pose Current robot pose
   * @param nodes_to_delete Output vector of nodes to deactivate
   */
  void deactivateNodes(const Pose& robot_pose, std::vector<vertex_t>& nodes_to_delete);

  /**
   * @brief Deallocate specified nodes and optionally save to file
   * @param nodes_to_delete Vector of nodes to deallocate
   * @param save_to_file Whether to save node data to file before deallocation
   */
  void deallocateNodes(const std::vector<vertex_t>& nodes_to_delete, bool save_to_file = true);

  /**
   * @brief Occupancy map of a node removed from the topological map, now owned by the holder
   */
  struct DetachedNodeMap
  {
    uint32_t index_;                          ///< Node index (file name map_<index>.xml)
    std::unique_ptr<OccupancyMap> grid_map_;  ///< Node occupancy map
    bool save_to_file_;                       ///< Whether it must be written before being released
  };

  /**
   * @brief Remove nodes' occupancy maps from the topological map (first half of deallocateNodes)
   *
   * Must be called from the thread that uses the map. After this call the map no longer
   * references the returned occupancy maps, so writeAndReleaseNodes() can run on another
   * thread. Nodes to be saved are marked as having a file and as pending until written;
   * allocateNodeMapFromFile() refuses to load a node whose write is pending.
   *
   * @param nodes_to_delete Nodes to remove (nodes without an occupancy map are skipped)
   * @param save_to_file Whether the maps must be written to file when released
   * @return The detached occupancy maps
   */
  std::vector<DetachedNodeMap> detachNodes(const std::vector<vertex_t>& nodes_to_delete, bool save_to_file = true);

  /**
   * @brief Write (if requested) and free detached node maps (second half of deallocateNodes)
   *
   * Safe to call from any thread: only touches the detached maps and the pending-write set.
   *
   * @param nodes Detached node maps; released on return
   */
  void writeAndReleaseNodes(std::vector<DetachedNodeMap>& nodes);

  /**
   * @brief Whether a detached node is still being written to file
   * @param index Node index
   */
  bool isNodeWritePending(uint32_t index) const;

  /**
   * @brief Get node containing a specific point (deprecated method)
   * @param point Query point
   * @param node Output node vertex
   * @return True if node found
   * @deprecated Use getNode() instead
   */
  bool getNodeDeprecated(const Point& point, vertex_t& node);

  /**
   * @brief Get node containing a specific point
   * @param point Query point
   * @param node Output node vertex
   * @return True if node found
   */
  bool getNode(const Point& point, vertex_t& node);

  /**
   * @brief Load each node's keyframe map (NodeKeyframeMap file) with its grid map from file, and
   *        release it with the grid map (localization: the map around the robot for the scan-to-map
   *        optimisation). Off by default (the SLAM writes these files only at export)
   */
  void setLoadKeyframeMaps(bool load)
  {
    load_keyframe_maps_ = load;
  }

  /** @brief Changes whenever a node keyframe map is loaded or released */
  uint64_t keyframeMapsVersion() const
  {
    return keyframe_maps_version_;
  }

  /** @brief Keyframe maps of the nodes in memory (shared: valid after the nodes are released) */
  std::vector<std::shared_ptr<const NodeKeyframeMap>> residentKeyframeMaps() const;

  /**
   * @brief Index of the node containing a point (look-up table), active or not
   * @return false if the point is outside the topological map
   */
  bool nodeIndexAt(const Point& point, uint32_t& index) const;

  /**
   * @brief Orientation of the frame of the node containing a map-frame point
   *
   * The frame used by the forEach*Near() visitors: a rotation about z by this angle (map to
   * node frame). Offsets between points in that frame map back to the map frame by rotating
   * them by -angle.
   *
   * @param point Query point in the map frame
   * @param angle Output rotation [rad]
   * @return True if the point lies in an allocated node
   */
  bool getNodeOrientation(const Point& point, float& angle);

  /**
   * @brief Get cell containing a specific point
   * @param point Query point
   * @param cell Output cell reference
   * @param node Output node vertex containing the cell
   * @param read_only Whether access is read-only
   * @return True if cell found
   */
  bool getCell(const Point& point, Cell& cell, vertex_t& node, bool read_only = true);

  /**
   * @brief Get planar features at specified location
   * @param x X coordinate
   * @param y Y coordinate
   * @param z Z coordinate
   * @param read_only Whether access is read-only
   * @return Vector of planar features at location
   */
  std::vector<Planar> getPlanars(const float& x, const float& y, const float& z, bool read_only = true);

  /**
   * @brief Get corner features at specified location
   * @param x X coordinate
   * @param y Y coordinate
   * @param z Z coordinate
   * @param read_only Whether access is read-only
   * @return Vector of corner features at location
   */
  std::vector<Corner> getCorners(const float& x, const float& y, const float& z, bool read_only = true);

  /**
   * @brief Get ground plane features at specified location
   * @param x X coordinate
   * @param y Y coordinate
   * @param z Z coordinate
   * @param read_only Whether access is read-only
   * @return Vector of ground plane features at location
   */
  std::vector<Point> getGroundPoints(const float& x, const float& y, const float& z, bool read_only = true);

  /**
   * @brief Visit, without copies, the corner features around a map-frame point
   *
   * Read-only (never allocates or loads nodes). Node occupancy maps are stored in the node's
   * aligned frame, so instead of rotating every candidate to the map frame (as getCorners()
   * does) the query point is rotated once to the node frame: the visitor receives the feature
   * and the query both in the node frame, and distances between them equal map-frame distances.
   *
   * @param query Point in the map frame
   * @param radius_cells 0: only the cell of the point (same candidates as getCorners());
   *                     1: also the 26 neighbouring cells (no misses at cell borders)
   * @param visit Called as visit(const Corner& feature, const Point& query_in_node_frame);
   *              return false to stop
   */
  template <typename Visitor>
  void forEachCornerNear(const Point& query, int radius_cells, Visitor&& visit)
  {
    forEachCellNear(query, radius_cells, [&](const CellData& data, const Point& q) { return data.corner_features_ == nullptr || visitAll(*data.corner_features_, q, visit); });
  }

  /** @brief Same as forEachCornerNear() for planar features */
  template <typename Visitor>
  void forEachPlanarNear(const Point& query, int radius_cells, Visitor&& visit)
  {
    forEachCellNear(query, radius_cells, [&](const CellData& data, const Point& q) { return data.planar_features_ == nullptr || visitAll(*data.planar_features_, q, visit); });
  }

  /** @brief Same as forEachCornerNear() for ground points */
  template <typename Visitor>
  void forEachGroundPointNear(const Point& query, int radius_cells, Visitor&& visit)
  {
    forEachCellNear(query, radius_cells, [&](const CellData& data, const Point& q) { return data.ground_plane_features_ == nullptr || visitAll(*data.ground_plane_features_, q, visit); });
  }

  /**
   * @brief Get all planar features from the map
   * @return Vector containing all planar features
   */
  std::vector<Planar> getPlanars();

  /**
   * @brief Get all corner features from the map
   * @return Vector containing all corner features
   */
  std::vector<Corner> getCorners();

  /**
   * @brief Get all ground plane features from the map
   * @return Vector containing all corner features
   */
  std::vector<Point> getGroundPoints();

  /**
   * @brief Insert planar feature into the map
   * @param planar Planar feature to insert
   * @return True if insertion successful
   */
  bool insert(const Planar& planar);

  /**
   * @brief Insert corner feature into the map
   * @param corner Corner feature to insert
   * @return True if insertion successful
   */
  bool insert(const Corner& corner);

  /**
   * @brief Insert ground plane feature into the map
   * @param ground_point Ground Plane feature to insert
   * @return True if insertion successful
   */
  bool insert(const Point& ground_point);

  /**
   * @brief Direct insert planar feature (bypasses validation)
   * @param planar Planar feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Planar& planar);

  /**
   * @brief Direct insert corner feature (bypasses validation)
   * @param corner Corner feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Corner& corner);

  /**
   * @brief Direct insert ground plane feature (bypasses validation)
   * @param ground_point Ground Plane feature to insert
   * @return True if insertion successful
   */
  bool directInsert(const Point& ground_point);

  /**
   * @brief Update planar feature location
   * @param old_planar Previous planar feature
   * @param new_planar Updated planar feature
   * @return True if update successful
   */
  bool update(const Planar& old_planar, const Planar& new_planar);

  /**
   * @brief Update corner feature location
   * @param old_corner Previous corner feature
   * @param new_corner Updated corner feature
   * @return True if update successful
   */
  bool update(const Corner& old_corner, const Corner& new_corner);

  /**
   * @brief Update groind point feature location
   * @param old_ground_point Previous ground plane feature
   * @param new_ground_point Updated ground plane feature
   * @return True if update successful
   */
  bool update(const Point& old_ground_point, const Point& new_ground_point);

  /**
   * @brief Get adjacent cells around a 3D location
   * @param x X coordinate
   * @param y Y coordinate
   * @param z Z coordinate
   * @param layers Number of adjacent layers to consider
   * @param node Output node containing the location
   * @param adjacent Output vector of adjacent cells
   * @return True if adjacent cells found
   */
  bool getAdjacent(const float& x, const float& y, const float& z, const int& layers, vertex_t& node, std::vector<Cell>& adjacent);

  /**
   * @brief Find nearest corner feature to input
   * @param input Query corner feature
   * @param nearest Output nearest corner feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Corner& input, Corner& nearest, float& sdist);

  /**
   * @brief Find nearest planar feature to input
   * @param input Query planar feature
   * @param nearest Output nearest planar feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Planar& input, Planar& nearest, float& sdist);

  /**
   * @brief Find nearest ground plane feature to input
   * @param input Query ground plane feature
   * @param nearest Output nearest ground plane feature
   * @param sdist Output squared distance to nearest feature
   * @return True if nearest feature found
   */
  bool findNearest(const Point& input, Point& nearest, float& sdist);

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
   * @brief Align point using reference point and rotation angle
   * @param in_pt Input point to align
   * @param reference Reference point for alignment
   * @param angle Rotation angle for alignment
   * @param out_pt Output aligned point
   */
  void alignPoint(const Point& in_pt, const Point& reference, const float& angle, Point& out_pt);

  /// @brief Boost graph instance representing topological structure
  Graph map_;

  /// @brief Vector of all graph vertices
  std::vector<vertex_t> graph_vertexes_;

  /// @brief Vector of currently active node vertices
  std::vector<vertex_t> active_nodes_vertexes_;

  /// @brief Vector of allocated node vertices
  std::vector<vertex_t> allocated_nodes_vertexes_;

  /// @brief Flag indicating if map has been initialized
  bool is_initialized_;

  /// @brief Flag indicating if initialization function was called
  bool init_function_called_;

  /// @brief Temporary occupancy map used before full initialization
  OccupancyMap* tmp_grid_map_;

  /// @brief Interface for communication with localization module
  LocalizationMappingInterface* localization_mapping_interface_;

  /// @brief Global semi-planes detected in the environment
  std::vector<SemiPlane> planes_;

  /// @brief Boolean flags indicating active status of nodes
  std::vector<bool> active_nodes_ref_;

  /// @brief Indices of nodes that have been saved to file
  std::vector<uint32_t> saved_nodes_;

private:
  /// @brief SLAM parameters configuration
  Parameters params_;

  bool load_keyframe_maps_ = false;
  uint64_t keyframe_maps_version_ = 0;

  /// @brief OpenCV image for spatial lookup table
  cv::Mat look_up_table_img_;

  /// @brief Resolution of the lookup table
  float look_up_table_res_;

  /// @brief Minimum X coordinate of lookup table
  float look_up_table_min_x_;

  /// @brief Minimum Y coordinate of lookup table
  float look_up_table_min_y_;

  /// @brief Maximum X coordinate of lookup table
  float look_up_table_max_x_;

  /// @brief Maximum Y coordinate of lookup table
  float look_up_table_max_y_;

  /// @brief Mutex for thread-safe access to temporary grid map
  std::mutex mtx_;

  /// @brief Rotates the query to its node frame and visits the cells around it (read-only)
  template <typename CellVisitor>
  void forEachCellNear(const Point& query, int radius_cells, CellVisitor&& visit)
  {
    vertex_t node;
    if (!getNode(query, node) || map_[node].grid_map_ == nullptr)
    {
      return;
    }
    Point q;
    alignPoint(query, Point(map_[node].center_.x_, map_[node].center_.y_, 0), map_[node].rectangle_orientation_, q);
    q.z_ = query.z_;
    map_[node].grid_map_->forEachCellNear(q.x_, q.y_, q.z_, radius_cells, [&](const CellData& data) { return visit(data, q); });
  }

  template <typename Feature, typename Visitor>
  static bool visitAll(const std::vector<Feature>& features, const Point& q, Visitor& visit)
  {
    for (const auto& feature : features)
    {
      if (!visit(feature, q))
      {
        return false;
      }
    }
    return true;
  }

  /// @brief Protects pending_node_writes_
  mutable std::mutex pending_node_writes_mtx_;

  /// @brief Indices of detached nodes whose file is not yet written
  std::set<uint32_t> pending_node_writes_;
};

}  // namespace vineslam_core
