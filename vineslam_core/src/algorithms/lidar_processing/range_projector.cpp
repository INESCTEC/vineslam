#include <vineslam_core/algorithms/lidar_processing/range_projector.h>
#include <vineslam_core/utils/constants.h>

#include <cmath>
#include <stdexcept>

namespace vineslam_core
{

// RangeImage Implementation
RangeImage::RangeImage(int vertical_scans, int horizontal_scans)
{
  range_mat_.resize(vertical_scans, horizontal_scans);
  points_.resize(vertical_scans * horizontal_scans);
  reset();
}

void RangeImage::reset()
{
  range_mat_.fill(-1.0f);
  std::fill(points_.begin(), points_.end(), Point(0, 0, 0));
  valid_points_count_ = 0;
}

bool RangeImage::isValid(int row, int col) const
{
  if (row < 0 || row >= range_mat_.rows() || col < 0 || col >= range_mat_.cols())
  {
    return false;
  }
  return range_mat_(row, col) > 0.0f;
}

const Point& RangeImage::getPoint(int row, int col) const
{
  if (row < 0 || row >= range_mat_.rows() || col < 0 || col >= range_mat_.cols())
  {
    static const Point invalid_point(0, 0, 0);
    return invalid_point;
  }

  size_t idx = static_cast<size_t>(col + row * range_mat_.cols());
  return points_[idx];
}

// RangeProjector Implementation
RangeProjector::RangeProjector(const RangeProjectorConfig& config) : config_(config)
{
}

bool RangeProjector::projectToRangeImage(const std::vector<Point>& input_cloud, RangeImage& range_image)
{
  // Create identity transform for no transformation case
  Tf identity_transform;
  std::array<float, 9> identity_rot = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
  std::array<float, 3> zero_trans = { 0, 0, 0 };
  identity_transform = Tf(identity_rot, zero_trans);

  return projectToRangeImage(input_cloud, identity_transform, range_image);
}

bool RangeProjector::projectToRangeImage(const std::vector<Point>& input_cloud, const Tf& transform, RangeImage& range_image)
{
  return project(input_cloud, transform, nullptr, range_image);
}

bool RangeProjector::projectToRangeImage(const std::vector<Point>& input_cloud, const std::vector<int>& rings, RangeImage& range_image)
{
  return project(input_cloud, Tf(), &rings, range_image);
}

bool RangeProjector::project(const std::vector<Point>& input_cloud, const Tf& transform, const std::vector<int>* rings, RangeImage& range_image)
{
  const bool by_ring = rings != nullptr && !config_.ring_to_row_.empty() && rings->size() == input_cloud.size();
  if (input_cloud.empty())
  {
    return false;
  }

  // Reset range image
  range_image.reset();

  // Process each point in the input cloud
  for (size_t i = 0; i < input_cloud.size(); ++i)
  {
    Point transformed_point = input_cloud[i] * transform;

    // Calculate range
    float range = transformed_point.norm3D();

    // Skip points that should be filtered
    if (shouldFilterPoint(transformed_point, range))
    {
      continue;
    }

    // Convert to range image coordinates
    int row, col;
    if (by_ring)
    {
      const int ring = (*rings)[i];
      row = ring >= 0 && ring < static_cast<int>(config_.ring_to_row_.size()) ? config_.ring_to_row_[ring] : -1;
      if (row < 0 || row >= config_.vertical_scans_ || !columnOf(transformed_point, col))
      {
        continue;
      }
    }
    else if (!pointToRangeImageCoords(transformed_point, row, col))
    {
      continue;
    }

    // Store range and point if this location is empty or closer
    float current_range = range_image.range_mat_(row, col);
    bool is_empty_cell = (current_range < 0.0f);
    bool is_closer = (range < current_range);

    if (is_empty_cell || is_closer)
    {
      range_image.range_mat_(row, col) = range;
      size_t idx = static_cast<size_t>(col + row * config_.horizontal_scans_);
      Point point_with_scanline = transformed_point;
      point_with_scanline.intensity_ = static_cast<float>(row);
      range_image.points_[idx] = point_with_scanline;

      if (is_empty_cell)
      {
        range_image.valid_points_count_++;
      }
    }
  }

  return range_image.valid_points_count_ > 0;
}

void RangeProjector::updateConfig(const RangeProjectorConfig& config)
{
  config_ = config;
}

bool RangeProjector::pointToRangeImageCoords(const Point& point, int& row, int& col) const
{
  // Calculate vertical angle
  float vertical_angle = std::atan2(point.z_, std::sqrt(point.x_ * point.x_ + point.y_ * point.y_));

  // Calculate row index
  row = static_cast<int>((vertical_angle + config_.vertical_angle_bottom_) / config_.ang_res_y_);

  if (row < 0 || row >= config_.vertical_scans_)
  {
    return false;
  }

  return columnOf(point, col);
}

bool RangeProjector::columnOf(const Point& point, int& col) const
{
  // Calculate horizontal angle
  float horizontal_angle = std::atan2(point.x_, point.y_);

  // Calculate column index
  col = static_cast<int>(-std::round((horizontal_angle - constants::M_2PI / 4.0f) / config_.ang_res_x_) + config_.horizontal_scans_ / 2);

  // Handle wraparound
  if (col >= config_.horizontal_scans_)
  {
    col -= config_.horizontal_scans_;
  }

  if (col < 0 || col >= config_.horizontal_scans_)
  {
    return false;
  }

  return true;
}

bool RangeProjector::shouldFilterPoint(const Point& point, float range) const
{
  // Filter by range
  if (range > config_.max_range_)
  {
    return true;
  }

  // Filter points too close to robot
  if (std::abs(point.x_) < config_.robot_dim_x_ && std::abs(point.y_) < config_.robot_dim_y_)
  {
    return true;
  }

  // Filter zero points
  if (range < 1e-6f)
  {
    return true;
  }

  return false;
}

std::unique_ptr<RangeProjector> createRangeProjectorForLidar(const std::string& lidar_type)
{
  RangeProjectorConfig config;

  if (lidar_type == "Velodyne")
  {
    config.vertical_scans_ = 16;
    config.horizontal_scans_ = 1800;
    config.vertical_angle_bottom_ = (15.0f + 0.1f) * constants::DEGREE_TO_RAD;
    config.ang_res_x_ = 0.2f * constants::DEGREE_TO_RAD;
    config.ang_res_y_ = 2.0f * constants::DEGREE_TO_RAD;
  }
  else if (lidar_type == "Robosense")
  {
    config.vertical_scans_ = 32;
    config.horizontal_scans_ = 1800;
    config.vertical_angle_bottom_ = 55.0f * constants::DEGREE_TO_RAD;
    config.ang_res_x_ = (360.0f / config.horizontal_scans_) * constants::DEGREE_TO_RAD;
    config.ang_res_y_ = (70.0f / (config.vertical_scans_ - 1)) * constants::DEGREE_TO_RAD;
  }
  else if (lidar_type == "Ouster")
  {
    config.vertical_scans_ = 64;
    config.horizontal_scans_ = 2048;
    config.vertical_angle_bottom_ = 21.1f * constants::DEGREE_TO_RAD;
    config.ang_res_x_ = (360.0f / config.horizontal_scans_) * constants::DEGREE_TO_RAD;
    config.ang_res_y_ = (42.37f / (config.vertical_scans_ - 1)) * constants::DEGREE_TO_RAD;
  }
  else
  {
    throw std::invalid_argument("Unknown LiDAR type: " + lidar_type);
  }

  return std::make_unique<RangeProjector>(config);
}

}  // namespace vineslam_core
