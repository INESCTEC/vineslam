/**
 * @file terrain_map.h
 * @brief Global terrain model for ground plane registration
 *
 * Maintains a 2.5D height field representation of the environment's ground surface.
 * Stores ground plane observations (centroid + normal) in a spatial hash grid.
 *
 * Key Features:
 * - Grid-based spatial hashing for O(1) lookup
 * - Running average with variance tracking for robustness
 * - Bilinear interpolation for smooth terrain queries
 * - Active region management similar to TopologicalMap
 * - Thread-safe operations
 * - Persistence (save/load)
 */

#pragma once

#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/tf.h>

#include <unordered_map>
#include <vector>
#include <memory>
#include <mutex>

namespace vineslam_core
{

/**
 * @brief Configuration for terrain map
 */
struct TerrainMapConfig
{
  /** @brief Grid cell resolution in meters (larger than occupancy map) */
  float cell_resolution_ = 1.0f;

  /** @brief Minimum observations before cell is considered valid */
  int min_observations_for_valid_cell_ = 3;

  /** @brief Maximum observations per cell (for running average cap) */
  int max_observations_per_cell_ = 20;

  /** @brief Height variance threshold (meters²) - reject noisy terrain */
  float height_variance_threshold_ = 0.5f;

  /** @brief Normal variance threshold (rad²) - reject inconsistent slopes */
  float normal_variance_threshold_ = 15.0f * constants::DEGREE_TO_RAD;

  /** @brief Maximum matching distance for terrain queries (meters) */
  float max_matching_distance_ = 10.0f;

  /** @brief Minimum normal similarity (dot product) for valid terrain */
  float min_normal_similarity_ = 0.7f;

  /** @brief Enable automatic pruning of distant cells */
  bool enable_cell_pruning_ = true;

  /** @brief Maximum number of cells to keep in memory */
  int max_cells_in_memory_ = 10000;

  /** @brief Active radius around robot (meters) */
  float active_radius_ = 30.0f;

  /** @brief Minimum terrain confidence for queries (0-1) */
  float min_terrain_confidence_ = 0.3f;
};

/**
 * @brief Grid key for spatial hashing
 *
 * Represents a discrete grid cell in 2D (x, y)
 */
struct GridKey
{
  int x_;  ///< Grid x coordinate
  int y_;  ///< Grid y coordinate

  /**
   * @brief Constructor
   */
  GridKey(int x, int y) : x_(x), y_(y)
  {
  }

  /**
   * @brief Equality operator for hash map
   */
  bool operator==(const GridKey& other) const
  {
    return x_ == other.x_ && y_ == other.y_;
  }
};

/**
 * @brief Hash function for GridKey
 *
 * Uses Cantor pairing function for efficient spatial hashing
 */
struct GridKeyHash
{
  std::size_t operator()(const GridKey& key) const
  {
    return (key.x_ + key.y_) * (key.x_ + key.y_ + 1) / 2 + key.y_;
  }
};

/**
 * @brief Terrain cell storing ground plane statistics
 *
 * Each cell maintains running statistics about ground observations:
 * - Average position (centroid)
 * - Average orientation (normal vector)
 * - Height variance (terrain roughness)
 * - Normal variance (slope consistency)
 */
struct TerrainCell
{
  /** @brief Average ground position (x, y, z in global frame) */
  Point centroid_;

  /** @brief Average ground normal (nx, ny, nz normalized) */
  Point normal_;

  /** @brief Mean height (z coordinate) */
  float height_mean_;

  /** @brief Height variance (meters²) - measures terrain roughness */
  float height_variance_;

  /** @brief Normal variance (rad²) - measures slope consistency */
  float normal_variance_;

  /** @brief Number of ground observations in this cell */
  int observation_count_;

  /** @brief Timestamp of last update (milliseconds) */
  int64_t last_update_time_;

  /** @brief Cell meets minimum observation and variance thresholds */
  bool is_valid_;

  /** @brief Quality confidence score (0-1) based on observations and consistency */
  float confidence_;

  /**
   * @brief Default constructor - initializes cell with default values
   */
  TerrainCell()
    : centroid_(0, 0, 0)
    , normal_(0, 0, 1)  // Default up vector
    , observation_count_(0)
    , height_mean_(0.0f)
    , height_variance_(0.0f)
    , normal_variance_(0.0f)
    , confidence_(0.0f)
    , is_valid_(false)
    , last_update_time_(0)
  {
  }
};

/**
 * @brief Global terrain map for ground plane registration
 *
 * Thread-safe class that maintains a 2.5D height field of the environment.
 * Similar architecture to TopologicalMap but specialized for ground plane data.
 *
 * Usage Pattern:
 * 1. Insert ground observations during mapping
 * 2. Query expected ground during localization
 * 3. Update active region as robot moves
 */
class TerrainMap
{
public:
  /**
   * @brief Constructor
   * @param config Terrain map configuration
   */
  explicit TerrainMap(const TerrainMapConfig& config = TerrainMapConfig());

  /**
   * @brief Destructor
   */
  ~TerrainMap();

  // ============================================================================
  // INSERTION
  // ============================================================================

  /**
   * @brief Insert ground plane observation
   *
   * Transforms ground plane to global frame and updates corresponding grid cell
   * with running average statistics. Thread-safe.
   *
   * @param ground_plane Ground plane in robot's base frame
   * @param robot_pose Robot pose in global frame
   * @return true if insertion successful
   */
  bool insertGroundObservation(const SemiPlane& ground_plane, const Pose& robot_pose);

  /**
   * @brief Batch insert multiple observations
   *
   * More efficient than repeated single insertions.
   *
   * @param ground_planes Vector of ground planes (base frame)
   * @param robot_poses Corresponding robot poses (global frame)
   * @return true if all insertions successful
   */
  bool insertGroundObservations(const std::vector<SemiPlane>& ground_planes, const std::vector<Pose>& robot_poses);

  // ============================================================================
  // CHARACTERIZATION
  // ============================================================================

  /**
   * @brief Calculate centroid and normal from a collection of points
   * @param points Input points representing ground observations
   * @param centroid Output centroid (mean position)
   * @param normal Output normal vector (unit vector perpendicular to best-fit plane)
   * @return true if calculation successful, false otherwise
   */
  static bool calculatePlaneProperties(const std::vector<Point>& points, Point& centroid, Point& normal);

  // ============================================================================
  // QUERY
  // ============================================================================

  /**
   * @brief Get expected ground plane at position
   *
   * Returns the stored ground plane for the grid cell containing the query position.
   * Uses nearest neighbor approach.
   *
   * @param position Query position (x, y in global frame)
   * @param expected_ground Output expected ground plane
   * @return true if valid ground plane found
   */
  bool getExpectedGround(const Point& position, SemiPlane& expected_ground) const;

  /**
   * @brief Get expected ground with bilinear interpolation
   *
   * Uses bilinear interpolation of the 4 surrounding grid cells for smoother
   * terrain representation. Falls back to nearest neighbor if insufficient data.
   *
   * @param position Query position (x, y in global frame)
   * @param expected_ground Output interpolated ground plane
   * @return true if valid ground plane found
   */
  bool getExpectedGroundInterpolated(const Point& position, SemiPlane& expected_ground) const;

  /**
   * @brief Get all terrain cells within radius
   *
   * Useful for terrain visualization or analysis.
   *
   * @param center Center position (global frame)
   * @param radius Search radius (meters)
   * @return Vector of terrain cells within radius
   */
  std::vector<TerrainCell> getCellsInRadius(const Point& center, float radius) const;

  /**
   * @brief Get all terrain cells
   *
   * Useful for terrain visualization or analysis.
   * @return Vector of terrain cells
   */
  std::unordered_map<GridKey, TerrainCell, GridKeyHash> getCells() const;

  /**
   * @brief Check if position has valid terrain data
   *
   * Quick check without returning full terrain cell.
   *
   * @param position Query position (global frame)
   * @return true if valid terrain exists at position
   */
  bool hasValidTerrain(const Point& position) const;

  // ============================================================================
  // ACTIVE REGION MANAGEMENT
  // ============================================================================

  /**
   * @brief Update active region based on robot position
   *
   * Similar to TopologicalMap::getActiveNodes().
   * Updates list of cells within active_radius_ and optionally prunes distant cells.
   *
   * @param robot_pose Current robot pose
   */
  void updateActiveRegion(const Pose& robot_pose);

  /**
   * @brief Statistics about terrain coverage
   */
  struct RegionStats
  {
    int total_cells_;       ///< Total cells in map
    int active_cells_;      ///< Cells within active radius
    int valid_cells_;       ///< Cells meeting validation criteria
    float coverage_area_;   ///< Covered area in square meters
    float avg_confidence_;  ///< Average confidence of valid cells
  };

  /**
   * @brief Get statistics about active region
   * @return Region statistics
   */
  RegionStats getRegionStats() const;

  // ============================================================================
  // PERSISTENCE
  // ============================================================================

  /**
   * @brief Save terrain map to binary file
   *
   * Format: [version][num_cells][config][cell_data...]
   *
   * @param filepath Output file path
   * @return true if save successful
   */
  bool saveToFile(const std::string& filepath) const;

  /**
   * @brief Load terrain map from binary file
   *
   * Clears existing map data before loading.
   *
   * @param filepath Input file path
   * @return true if load successful
   */
  bool loadFromFile(const std::string& filepath);

  /**
   * @brief Export terrain as point cloud for visualization
   *
   * Returns centroid of each valid cell for RViz display.
   *
   * @return Vector of points representing terrain
   */
  std::vector<Point> exportAsPointCloud() const;

  // ============================================================================
  // CONFIGURATION
  // ============================================================================

  /**
   * @brief Update configuration
   * @param config New configuration
   */
  void updateConfig(const TerrainMapConfig& config);

  /**
   * @brief Get current configuration
   * @return Current configuration
   */
  TerrainMapConfig getConfig() const
  {
    return config_;
  }

private:
  // ============================================================================
  // INTERNAL HELPERS
  // ============================================================================

  /**
   * @brief Convert world position to grid key
   * @param position World position
   * @return Grid key (discrete cell coordinates)
   */
  GridKey positionToGridKey(const Point& position) const;

  /**
   * @brief Convert grid key to world position (cell center)
   * @param key Grid key
   * @return World position of cell center
   */
  Point gridKeyToPosition(const GridKey& key) const;

  /**
   * @brief Get or create terrain cell
   *
   * If cell doesn't exist, creates new one. Returns nullptr if memory limit reached.
   *
   * @param key Grid key
   * @return Pointer to cell (or nullptr)
   */
  TerrainCell* getOrCreateCell(const GridKey& key);

  /**
   * @brief Get terrain cell (read-only)
   * @param key Grid key
   * @return Const pointer to cell (or nullptr)
   */
  const TerrainCell* getCell(const GridKey& key) const;

  /**
   * @brief Update cell with new ground observation
   *
   * Uses running average (Welford's algorithm) for variance tracking.
   * Caps at max_observations_per_cell_ to prevent old data dominating.
   *
   * @param cell Cell to update
   * @param centroid New observation centroid
   * @param normal New observation normal
   * @param timestamp Update timestamp
   */
  void updateCell(TerrainCell* cell, const Point& centroid, const Point& normal, int64_t timestamp);

  /**
   * @brief Validate cell after update
   *
   * Checks observation count and variance thresholds to set is_valid_ flag.
   * Computes confidence score.
   *
   * @param cell Cell to validate
   */
  void validateCell(TerrainCell* cell);

  /**
   * @brief Transform ground plane to global frame
   * @param ground_plane Ground plane in base frame
   * @param robot_pose Robot pose in global frame
   * @return Ground plane in global frame
   */
  SemiPlane transformGroundToGlobal(const SemiPlane& ground_plane, const Pose& robot_pose) const;

  /**
   * @brief Prune distant or old cells
   *
   * Removes cells beyond active_radius_ * 1.5 to manage memory.
   *
   * @param current_position Current robot position
   */
  void pruneCells(const Point& current_position);

  /**
   * @brief Compute confidence score for cell
   *
   * Confidence based on:
   * - Number of observations (saturates at max)
   * - Low height variance (consistent elevation)
   * - Low normal variance (consistent slope)
   *
   * @param cell Terrain cell
   * @return Confidence score (0-1)
   */
  float computeConfidence(const TerrainCell& cell) const;

  /**
   * @brief Calculate plane normal using Principal Component Analysis
   * @param points Input points
   * @param centroid Pre-calculated centroid
   * @param normal Output normal vector
   * @return true if successful
   */
  static bool calculateNormalPCA(const std::vector<Point>& points, const Point& centroid, Point& normal);

  /**
   * @brief Calculate plane normal using cross product method (faster, less accurate)
   * @param points Input points
   * @param centroid Pre-calculated centroid
   * @param normal Output normal vector
   * @return true if successful
   */
  static bool calculateNormalCrossProduct(const std::vector<Point>& points, const Point& centroid, Point& normal);

  // ============================================================================
  // DATA MEMBERS
  // ============================================================================

  /** @brief Configuration parameters */
  TerrainMapConfig config_;

  /** @brief Spatial hash map: (grid_x, grid_y) -> TerrainCell */
  std::unordered_map<GridKey, TerrainCell, GridKeyHash> cells_;

  /** @brief Keys of cells within active_radius_ of robot */
  std::vector<GridKey> active_cells_;

  /** @brief Mutex for thread-safe operations */
  mutable std::mutex mutex_;

  /** @brief Total number of ground observations inserted */
  int total_observations_;

  /** @brief Last known robot position for pruning */
  Point last_robot_position_;
};

}  // namespace vineslam_core
