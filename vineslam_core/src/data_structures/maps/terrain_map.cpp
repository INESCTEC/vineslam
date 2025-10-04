#include <vineslam_core/data_structures/maps/terrain_map.h>
#include <vineslam_core/utils/constants.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <chrono>

namespace vineslam_core
{

// ============================================================================
// TerrainMap Implementation
// ============================================================================

TerrainMap::TerrainMap(const TerrainMapConfig& config) : config_(config), total_observations_(0), last_robot_position_(0, 0, 0)
{
  cells_.reserve(config_.max_cells_in_memory_);
  active_cells_.reserve(1000);
}

TerrainMap::~TerrainMap()
{
  std::lock_guard<std::mutex> lock(mutex_);
  cells_.clear();
}

// ============================================================================
// INSERTION
// ============================================================================

bool TerrainMap::insertGroundObservation(const SemiPlane& ground_plane, const Pose& robot_pose)
{
  if (ground_plane.points_.empty())
  {
    return false;
  }

  // Transform ground plane to global frame
  SemiPlane global_ground = transformGroundToGlobal(ground_plane, robot_pose);

  // Get current timestamp
  auto now = std::chrono::system_clock::now();
  int64_t timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();

  // Lock for thread-safe insertion
  std::lock_guard<std::mutex> lock(mutex_);

  // Get or create cell for this observation
  GridKey key = positionToGridKey(global_ground.centroid_);
  TerrainCell* cell = getOrCreateCell(key);

  if (!cell)
  {
    return false;
  }

  // Update cell with new observation
  updateCell(cell, global_ground.centroid_, global_ground.normal_, timestamp);

  // Validate cell after update
  validateCell(cell);

  total_observations_++;

  return true;
}

bool TerrainMap::insertGroundObservations(const std::vector<SemiPlane>& ground_planes, const std::vector<Pose>& robot_poses)
{
  if (ground_planes.size() != robot_poses.size())
  {
    return false;
  }

  bool all_success = true;
  for (size_t i = 0; i < ground_planes.size(); ++i)
  {
    if (!insertGroundObservation(ground_planes[i], robot_poses[i]))
    {
      all_success = false;
    }
  }

  return all_success;
}

// ============================================================================
// QUERY
// ============================================================================

bool TerrainMap::getExpectedGround(const Point& position, SemiPlane& expected_ground) const
{
  std::lock_guard<std::mutex> lock(mutex_);

  GridKey key = positionToGridKey(position);
  const TerrainCell* cell = getCell(key);

  if (!cell || !cell->is_valid_)
  {
    return false;
  }

  // Check confidence threshold
  if (cell->confidence_ < config_.min_terrain_confidence_)
  {
    return false;
  }

  // Construct semi-plane from cell data
  expected_ground.centroid_ = cell->centroid_;
  expected_ground.normal_ = cell->normal_;

  // Create a simple rectangular ground patch for visualization
  // (In practice, you might want to store actual convex hull)
  float half_res = config_.cell_resolution_ / 2.0f;
  expected_ground.points_.clear();
  expected_ground.points_.push_back(Point(cell->centroid_.x_ - half_res, cell->centroid_.y_ - half_res, cell->centroid_.z_));
  expected_ground.points_.push_back(Point(cell->centroid_.x_ + half_res, cell->centroid_.y_ - half_res, cell->centroid_.z_));
  expected_ground.points_.push_back(Point(cell->centroid_.x_ + half_res, cell->centroid_.y_ + half_res, cell->centroid_.z_));
  expected_ground.points_.push_back(Point(cell->centroid_.x_ - half_res, cell->centroid_.y_ + half_res, cell->centroid_.z_));

  expected_ground.area_ = config_.cell_resolution_ * config_.cell_resolution_;

  return true;
}

bool TerrainMap::getExpectedGroundInterpolated(const Point& position, SemiPlane& expected_ground) const
{
  std::lock_guard<std::mutex> lock(mutex_);

  // Get the 4 surrounding grid cells for bilinear interpolation
  float cell_x = position.x_ / config_.cell_resolution_;
  float cell_y = position.y_ / config_.cell_resolution_;

  int x0 = static_cast<int>(std::floor(cell_x));
  int y0 = static_cast<int>(std::floor(cell_y));
  int x1 = x0 + 1;
  int y1 = y0 + 1;

  // Get the 4 corner cells
  const TerrainCell* c00 = getCell(GridKey(x0, y0));
  const TerrainCell* c10 = getCell(GridKey(x1, y0));
  const TerrainCell* c01 = getCell(GridKey(x0, y1));
  const TerrainCell* c11 = getCell(GridKey(x1, y1));

  // Count valid cells
  int valid_count = 0;
  if (c00 && c00->is_valid_)
    valid_count++;
  if (c10 && c10->is_valid_)
    valid_count++;
  if (c01 && c01->is_valid_)
    valid_count++;
  if (c11 && c11->is_valid_)
    valid_count++;

  // Need at least 2 valid cells for interpolation
  if (valid_count < 2)
  {
    // Fallback to nearest neighbor
    return getExpectedGround(position, expected_ground);
  }

  // Compute interpolation weights
  float fx = cell_x - x0;
  float fy = cell_y - y0;

  // Interpolate centroid and normal
  Point interpolated_centroid(0, 0, 0);
  Point interpolated_normal(0, 0, 0);
  float total_weight = 0.0f;

  auto addContribution = [&](const TerrainCell* cell, float weight) {
    if (cell && cell->is_valid_)
    {
      interpolated_centroid = interpolated_centroid + (cell->centroid_ * weight);
      interpolated_normal = interpolated_normal + (cell->normal_ * weight);
      total_weight += weight;
    }
  };

  addContribution(c00, (1.0f - fx) * (1.0f - fy));
  addContribution(c10, fx * (1.0f - fy));
  addContribution(c01, (1.0f - fx) * fy);
  addContribution(c11, fx * fy);

  if (total_weight < 0.01f)
  {
    return false;
  }

  // Normalize
  interpolated_centroid = interpolated_centroid / total_weight;
  interpolated_normal = interpolated_normal / total_weight;

  // Normalize normal vector
  float normal_length = std::sqrt(interpolated_normal.x_ * interpolated_normal.x_ + interpolated_normal.y_ * interpolated_normal.y_ + interpolated_normal.z_ * interpolated_normal.z_);
  if (normal_length > 0.01f)
  {
    interpolated_normal = interpolated_normal / normal_length;
  }
  else
  {
    interpolated_normal = Point(0, 0, 1);  // Default up
  }

  // Construct output
  expected_ground.centroid_ = interpolated_centroid;
  expected_ground.normal_ = interpolated_normal;
  expected_ground.points_.clear();
  expected_ground.area_ = config_.cell_resolution_ * config_.cell_resolution_;

  return true;
}

std::vector<TerrainCell> TerrainMap::getCellsInRadius(const Point& center, float radius) const
{
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<TerrainCell> result;

  // Compute grid bounds
  int grid_radius = static_cast<int>(std::ceil(radius / config_.cell_resolution_));
  GridKey center_key = positionToGridKey(center);

  for (int dx = -grid_radius; dx <= grid_radius; ++dx)
  {
    for (int dy = -grid_radius; dy <= grid_radius; ++dy)
    {
      GridKey key(center_key.x_ + dx, center_key.y_ + dy);
      const TerrainCell* cell = getCell(key);

      if (cell && cell->is_valid_)
      {
        // Check actual distance
        float dist = std::sqrt((cell->centroid_.x_ - center.x_) * (cell->centroid_.x_ - center.x_) + (cell->centroid_.y_ - center.y_) * (cell->centroid_.y_ - center.y_));

        if (dist <= radius)
        {
          result.push_back(*cell);
        }
      }
    }
  }

  return result;
}

bool TerrainMap::hasValidTerrain(const Point& position) const
{
  std::lock_guard<std::mutex> lock(mutex_);

  GridKey key = positionToGridKey(position);
  const TerrainCell* cell = getCell(key);

  return cell && cell->is_valid_ && cell->confidence_ >= config_.min_terrain_confidence_;
}

// ============================================================================
// ACTIVE REGION MANAGEMENT
// ============================================================================

void TerrainMap::updateActiveRegion(const Pose& robot_pose)
{
  std::lock_guard<std::mutex> lock(mutex_);

  Point robot_position(robot_pose.x_, robot_pose.y_, robot_pose.z_);
  last_robot_position_ = robot_position;

  // Update active cells list
  active_cells_.clear();

  // Get cells within active radius
  int grid_radius = static_cast<int>(std::ceil(config_.active_radius_ / config_.cell_resolution_));
  GridKey robot_key = positionToGridKey(robot_position);

  for (int dx = -grid_radius; dx <= grid_radius; ++dx)
  {
    for (int dy = -grid_radius; dy <= grid_radius; ++dy)
    {
      GridKey key(robot_key.x_ + dx, robot_key.y_ + dy);

      if (cells_.find(key) != cells_.end())
      {
        active_cells_.push_back(key);
      }
    }
  }

  // Prune distant cells if enabled
  if (config_.enable_cell_pruning_ && cells_.size() > config_.max_cells_in_memory_)
  {
    pruneCells(robot_position);
  }
}

TerrainMap::RegionStats TerrainMap::getRegionStats() const
{
  std::lock_guard<std::mutex> lock(mutex_);

  RegionStats stats;
  stats.total_cells_ = cells_.size();
  stats.active_cells_ = active_cells_.size();
  stats.valid_cells_ = 0;
  stats.coverage_area_ = 0.0f;
  stats.avg_confidence_ = 0.0f;

  float confidence_sum = 0.0f;

  for (const auto& pair : cells_)
  {
    if (pair.second.is_valid_)
    {
      stats.valid_cells_++;
      confidence_sum += pair.second.confidence_;
    }
  }

  stats.coverage_area_ = stats.valid_cells_ * config_.cell_resolution_ * config_.cell_resolution_;
  stats.avg_confidence_ = (stats.valid_cells_ > 0) ? confidence_sum / stats.valid_cells_ : 0.0f;

  return stats;
}

// ============================================================================
// PERSISTENCE
// ============================================================================

bool TerrainMap::saveToFile(const std::string& filepath) const
{
  std::lock_guard<std::mutex> lock(mutex_);

  std::ofstream file(filepath, std::ios::binary);
  if (!file.is_open())
  {
    return false;
  }

  // Write header
  uint32_t version = 1;
  uint32_t num_cells = cells_.size();
  file.write(reinterpret_cast<const char*>(&version), sizeof(version));
  file.write(reinterpret_cast<const char*>(&num_cells), sizeof(num_cells));

  // Write config
  file.write(reinterpret_cast<const char*>(&config_), sizeof(config_));

  // Write cells
  for (const auto& pair : cells_)
  {
    const GridKey& key = pair.first;
    const TerrainCell& cell = pair.second;

    file.write(reinterpret_cast<const char*>(&key.x_), sizeof(key.x_));
    file.write(reinterpret_cast<const char*>(&key.y_), sizeof(key.y_));
    file.write(reinterpret_cast<const char*>(&cell), sizeof(cell));
  }

  file.close();
  return true;
}

bool TerrainMap::loadFromFile(const std::string& filepath)
{
  std::lock_guard<std::mutex> lock(mutex_);

  std::ifstream file(filepath, std::ios::binary);
  if (!file.is_open())
  {
    return false;
  }

  // Read header
  uint32_t version, num_cells;
  file.read(reinterpret_cast<char*>(&version), sizeof(version));
  file.read(reinterpret_cast<char*>(&num_cells), sizeof(num_cells));

  if (version != 1)
  {
    return false;
  }

  // Read config
  file.read(reinterpret_cast<char*>(&config_), sizeof(config_));

  // Clear existing data
  cells_.clear();
  cells_.reserve(num_cells);

  // Read cells
  for (uint32_t i = 0; i < num_cells; ++i)
  {
    int key_x, key_y;
    TerrainCell cell;

    file.read(reinterpret_cast<char*>(&key_x), sizeof(key_x));
    file.read(reinterpret_cast<char*>(&key_y), sizeof(key_y));
    file.read(reinterpret_cast<char*>(&cell), sizeof(cell));

    cells_[GridKey(key_x, key_y)] = cell;
  }

  file.close();
  return true;
}

std::vector<Point> TerrainMap::exportAsPointCloud() const
{
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<Point> cloud;
  cloud.reserve(cells_.size());

  for (const auto& pair : cells_)
  {
    if (pair.second.is_valid_)
    {
      cloud.push_back(pair.second.centroid_);
    }
  }

  return cloud;
}

// ============================================================================
// CONFIGURATION
// ============================================================================

void TerrainMap::updateConfig(const TerrainMapConfig& config)
{
  std::lock_guard<std::mutex> lock(mutex_);
  config_ = config;
}

// ============================================================================
// INTERNAL HELPERS
// ============================================================================

GridKey TerrainMap::positionToGridKey(const Point& position) const
{
  int x = static_cast<int>(std::floor(position.x_ / config_.cell_resolution_));
  int y = static_cast<int>(std::floor(position.y_ / config_.cell_resolution_));
  return GridKey(x, y);
}

Point TerrainMap::gridKeyToPosition(const GridKey& key) const
{
  float x = (key.x_ + 0.5f) * config_.cell_resolution_;
  float y = (key.y_ + 0.5f) * config_.cell_resolution_;
  return Point(x, y, 0);
}

TerrainCell* TerrainMap::getOrCreateCell(const GridKey& key)
{
  auto it = cells_.find(key);
  if (it != cells_.end())
  {
    return &(it->second);
  }

  // Check memory limit
  if (cells_.size() >= config_.max_cells_in_memory_)
  {
    return nullptr;
  }

  // Create new cell
  TerrainCell new_cell;
  Point center = gridKeyToPosition(key);
  new_cell.centroid_ = center;

  cells_[key] = new_cell;
  return &cells_[key];
}

const TerrainCell* TerrainMap::getCell(const GridKey& key) const
{
  auto it = cells_.find(key);
  if (it != cells_.end())
  {
    return &(it->second);
  }
  return nullptr;
}

void TerrainMap::updateCell(TerrainCell* cell, const Point& centroid, const Point& normal, int64_t timestamp)
{
  if (!cell)
  {
    return;
  }

  int n = cell->observation_count_;

  if (n == 0)
  {
    // First observation
    cell->centroid_ = centroid;
    cell->normal_ = normal;
    cell->height_mean_ = centroid.z_;
    cell->height_variance_ = 0.0f;
    cell->normal_variance_ = 0.0f;
  }
  else if (n < config_.max_observations_per_cell_)
  {
    // Running average update

    // Update centroid (simple average)
    cell->centroid_ = Point((cell->centroid_.x_ * n + centroid.x_) / (n + 1), (cell->centroid_.y_ * n + centroid.y_) / (n + 1), (cell->centroid_.z_ * n + centroid.z_) / (n + 1));

    // Update normal (average and normalize)
    Point avg_normal = Point((cell->normal_.x_ * n + normal.x_) / (n + 1), (cell->normal_.y_ * n + normal.y_) / (n + 1), (cell->normal_.z_ * n + normal.z_) / (n + 1));

    // Normalize
    float length = std::sqrt(avg_normal.x_ * avg_normal.x_ + avg_normal.y_ * avg_normal.y_ + avg_normal.z_ * avg_normal.z_);
    if (length > 0.01f)
    {
      cell->normal_ = Point(avg_normal.x_ / length, avg_normal.y_ / length, avg_normal.z_ / length);
    }

    // Update height variance (Welford's online algorithm)
    float delta = centroid.z_ - cell->height_mean_;
    cell->height_mean_ = (cell->height_mean_ * n + centroid.z_) / (n + 1);
    float delta2 = centroid.z_ - cell->height_mean_;
    cell->height_variance_ = (cell->height_variance_ * n + delta * delta2) / (n + 1);

    // Update normal variance (simplified - angle difference)
    float dot_product = cell->normal_.x_ * normal.x_ + cell->normal_.y_ * normal.y_ + cell->normal_.z_ * normal.z_;
    dot_product = std::max(-1.0f, std::min(1.0f, dot_product));  // Clamp
    float angle_diff = std::acos(dot_product);
    cell->normal_variance_ = (cell->normal_variance_ * n + angle_diff * angle_diff) / (n + 1);
  }
  // else: reached max observations, stop updating statistics

  cell->observation_count_++;
  cell->last_update_time_ = timestamp;
}

void TerrainMap::validateCell(TerrainCell* cell)
{
  if (!cell)
  {
    return;
  }

  // Check minimum observations
  if (cell->observation_count_ < config_.min_observations_for_valid_cell_)
  {
    cell->is_valid_ = false;
    cell->confidence_ = 0.0f;
    return;
  }

  // Check variance thresholds
  bool height_ok = cell->height_variance_ < config_.height_variance_threshold_ * config_.height_variance_threshold_;
  bool normal_ok = cell->normal_variance_ < config_.normal_variance_threshold_ * config_.normal_variance_threshold_;

  cell->is_valid_ = height_ok && normal_ok;

  if (cell->is_valid_)
  {
    cell->confidence_ = computeConfidence(*cell);
  }
  else
  {
    cell->confidence_ = 0.0f;
  }
}

SemiPlane TerrainMap::transformGroundToGlobal(const SemiPlane& ground_plane, const Pose& robot_pose) const
{
  // Create transformation matrix
  std::array<float, 9> rot_matrix;
  robot_pose.toRotMatrix(rot_matrix);
  std::array<float, 3> translation = { robot_pose.x_, robot_pose.y_, robot_pose.z_ };
  Tf transform(rot_matrix, translation);

  // Transform ground plane
  SemiPlane global_ground = ground_plane;

  // Transform centroid
  global_ground.centroid_ = ground_plane.centroid_ * transform;

  // Transform normal (rotation only, no translation)
  Point local_normal = ground_plane.normal_;
  global_ground.normal_ = Point(rot_matrix[0] * local_normal.x_ + rot_matrix[1] * local_normal.y_ + rot_matrix[2] * local_normal.z_, rot_matrix[3] * local_normal.x_ + rot_matrix[4] * local_normal.y_ + rot_matrix[5] * local_normal.z_,
                                rot_matrix[6] * local_normal.x_ + rot_matrix[7] * local_normal.y_ + rot_matrix[8] * local_normal.z_);

  // Normalize
  float length = std::sqrt(global_ground.normal_.x_ * global_ground.normal_.x_ + global_ground.normal_.y_ * global_ground.normal_.y_ + global_ground.normal_.z_ * global_ground.normal_.z_);
  if (length > 0.01f)
  {
    global_ground.normal_ = global_ground.normal_ / length;
  }

  // Transform all points
  global_ground.points_.clear();
  for (const auto& pt : ground_plane.points_)
  {
    global_ground.points_.push_back(pt * transform);
  }

  return global_ground;
}

void TerrainMap::pruneCells(const Point& current_position)
{
  // Remove cells far from robot
  float prune_distance = config_.active_radius_ * 1.5f;  // 50% margin

  auto it = cells_.begin();
  while (it != cells_.end())
  {
    Point cell_center = gridKeyToPosition(it->first);
    float dist = std::sqrt((cell_center.x_ - current_position.x_) * (cell_center.x_ - current_position.x_) + (cell_center.y_ - current_position.y_) * (cell_center.y_ - current_position.y_));

    if (dist > prune_distance)
    {
      it = cells_.erase(it);
    }
    else
    {
      ++it;
    }
  }
}

float TerrainMap::computeConfidence(const TerrainCell& cell) const
{
  // Confidence based on:
  // 1. Number of observations (saturates at max_observations)
  // 2. Low variance (height and normal consistency)

  float obs_factor = std::min(1.0f, static_cast<float>(cell.observation_count_) / config_.max_observations_per_cell_);

  // Height variance factor (exponential decay)
  float height_var_factor = std::exp(-cell.height_variance_ / (config_.height_variance_threshold_ * config_.height_variance_threshold_));

  // Normal variance factor (exponential decay)
  float normal_var_factor = std::exp(-cell.normal_variance_ / (config_.normal_variance_threshold_ * config_.normal_variance_threshold_));

  // Combined confidence
  float confidence = obs_factor * height_var_factor * normal_var_factor;

  return std::max(0.0f, std::min(1.0f, confidence));
}

}  // namespace vineslam_core
