#include <vineslam_core/algorithms/mapping/map_2d.h>

#include <vineslam_core/algorithms/mapping/keyframe_cloud_store.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace vineslam_core
{

Map2DBuilder::Map2DBuilder(const Map2DConfig& config) : config_(config)
{
}

int64_t Map2DBuilder::key(int32_t ix, int32_t iy)
{
  return (static_cast<int64_t>(ix) << 32) | static_cast<uint32_t>(iy);
}

int32_t Map2DBuilder::index(float v) const
{
  return static_cast<int32_t>(std::floor(v / config_.resolution_));
}

void Map2DBuilder::extendBounds(int32_t ix, int32_t iy)
{
  if (!has_bounds_)
  {
    min_ix_ = max_ix_ = ix;
    min_iy_ = max_iy_ = iy;
    has_bounds_ = true;
    return;
  }
  min_ix_ = std::min(min_ix_, ix);
  max_ix_ = std::max(max_ix_, ix);
  min_iy_ = std::min(min_iy_, iy);
  max_iy_ = std::max(max_iy_, iy);
}

void Map2DBuilder::addGround(const Eigen::Vector3f& p)
{
  if (finished_ || !p.allFinite())
  {
    return;
  }
  const int32_t ix = index(p.x()), iy = index(p.y());
  GroundCell& c = ground_[key(ix, iy)];
  c.sum_ += p.z();
  ++c.count_;
  extendBounds(ix, iy);
}

void Map2DBuilder::addTrajectory(float x, float y)
{
  if (finished_ || !std::isfinite(x) || !std::isfinite(y))
  {
    return;
  }
  trajectory_.emplace_back(x, y);
  const float r = config_.trajectory_free_radius_;
  extendBounds(index(x - r), index(y - r));
  extendBounds(index(x + r), index(y + r));
}

bool Map2DBuilder::finishGround()
{
  if (finished_)
  {
    return width_ > 0;
  }
  finished_ = true;
  if (!has_bounds_)
  {
    return false;
  }
  width_ = static_cast<uint32_t>(max_ix_ - min_ix_ + 1);
  height_ = static_cast<uint32_t>(max_iy_ - min_iy_ + 1);
  const size_t n = static_cast<size_t>(width_) * height_;
  ground_ref_.assign(n, std::numeric_limits<float>::quiet_NaN());
  free_.assign(n, 0);
  hits_.assign(n, 0);

  // Ground cells: mean height, free
  std::vector<float> mean(n, 0.0f);
  std::vector<uint8_t> has(n, 0);
  for (const auto& kv : ground_)
  {
    const int32_t ix = static_cast<int32_t>(kv.first >> 32);
    const int32_t iy = static_cast<int32_t>(static_cast<uint32_t>(kv.first & 0xffffffff));
    const size_t i = static_cast<size_t>(iy - min_iy_) * width_ + static_cast<size_t>(ix - min_ix_);
    mean[i] = static_cast<float>(kv.second.sum_ / kv.second.count_);
    has[i] = 1;
    free_[i] = 1;
  }
  ground_.clear();

  // Local ground: own mean, else the mean of the ground cells in the (2k+1)^2 window (summed-area
  // tables, each ground cell counted once whatever its number of points)
  const int32_t k = static_cast<int32_t>(std::ceil(config_.ground_search_radius_ / config_.resolution_));
  const size_t W = width_ + 1;
  std::vector<double> sum((height_ + 1) * W, 0.0);
  std::vector<uint32_t> cnt((height_ + 1) * W, 0);
  for (uint32_t r = 0; r < height_; ++r)
  {
    for (uint32_t c = 0; c < width_; ++c)
    {
      const size_t i = static_cast<size_t>(r) * width_ + c;
      sum[(r + 1) * W + c + 1] = sum[r * W + c + 1] + sum[(r + 1) * W + c] - sum[r * W + c] + (has[i] ? mean[i] : 0.0);
      cnt[(r + 1) * W + c + 1] = cnt[r * W + c + 1] + cnt[(r + 1) * W + c] - cnt[r * W + c] + has[i];
    }
  }
  for (int32_t r = 0; r < static_cast<int32_t>(height_); ++r)
  {
    for (int32_t c = 0; c < static_cast<int32_t>(width_); ++c)
    {
      const size_t i = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
      if (has[i])
      {
        ground_ref_[i] = mean[i];
        continue;
      }
      const size_t r0 = static_cast<size_t>(std::max(0, r - k)), r1 = static_cast<size_t>(std::min(static_cast<int32_t>(height_) - 1, r + k)) + 1;
      const size_t c0 = static_cast<size_t>(std::max(0, c - k)), c1 = static_cast<size_t>(std::min(static_cast<int32_t>(width_) - 1, c + k)) + 1;
      const uint32_t m = cnt[r1 * W + c1] - cnt[r0 * W + c1] - cnt[r1 * W + c0] + cnt[r0 * W + c0];
      if (m > 0)
      {
        ground_ref_[i] = static_cast<float>((sum[r1 * W + c1] - sum[r0 * W + c1] - sum[r1 * W + c0] + sum[r0 * W + c0]) / m);
      }
    }
  }

  // Trajectory: free discs
  const float rad = config_.trajectory_free_radius_;
  for (const auto& t : trajectory_)
  {
    for (int32_t iy = index(t.y() - rad); iy <= index(t.y() + rad); ++iy)
    {
      for (int32_t ix = index(t.x() - rad); ix <= index(t.x() + rad); ++ix)
      {
        const float cx = (static_cast<float>(ix) + 0.5f) * config_.resolution_ - t.x();
        const float cy = (static_cast<float>(iy) + 0.5f) * config_.resolution_ - t.y();
        if (cx * cx + cy * cy <= rad * rad)
        {
          free_[static_cast<size_t>(iy - min_iy_) * width_ + static_cast<size_t>(ix - min_ix_)] = 1;
        }
      }
    }
  }
  trajectory_.clear();
  trajectory_.shrink_to_fit();
  return true;
}

void Map2DBuilder::addObstacleCandidate(const Eigen::Vector3f& p)
{
  if (!finished_ || width_ == 0 || !p.allFinite())
  {
    return;
  }
  const int32_t ix = index(p.x()) - min_ix_, iy = index(p.y()) - min_iy_;
  if (ix < 0 || iy < 0 || ix >= static_cast<int32_t>(width_) || iy >= static_cast<int32_t>(height_))
  {
    return;
  }
  const size_t i = static_cast<size_t>(iy) * width_ + static_cast<size_t>(ix);
  const float ref = ground_ref_[i];
  if (std::isnan(ref))
  {
    return;
  }
  const float h = p.z() - ref;
  if (h >= config_.obstacle_min_height_ && h <= config_.obstacle_max_height_)
  {
    ++hits_[i];
  }
}

Map2D Map2DBuilder::build() const
{
  Map2D map;
  if (!finished_ || width_ == 0)
  {
    return map;
  }
  map.resolution_ = config_.resolution_;
  map.origin_x_ = static_cast<double>(min_ix_) * config_.resolution_;
  map.origin_y_ = static_cast<double>(min_iy_) * config_.resolution_;
  map.width_ = width_;
  map.height_ = height_;
  map.cells_.assign(static_cast<size_t>(width_) * height_, Map2DCell::UNKNOWN);
  const uint32_t min_hits = std::max<uint32_t>(1, config_.min_obstacle_points_);
  for (uint32_t r = 0; r < height_; ++r)
  {
    const size_t row_out = static_cast<size_t>(height_ - 1 - r) * width_;
    for (uint32_t c = 0; c < width_; ++c)
    {
      const size_t i = static_cast<size_t>(r) * width_ + c;
      if (hits_[i] >= min_hits)
      {
        map.cells_[row_out + c] = Map2DCell::OCCUPIED;
      }
      else if (free_[i])
      {
        map.cells_[row_out + c] = Map2DCell::FREE;
      }
    }
  }
  return map;
}

bool buildMap2DFromKeyframeFiles(const std::vector<std::string>& files, const std::unordered_map<size_t, Eigen::Isometry3f>& poses, const Map2DConfig& config, Map2D& map, std::string* error)
{
  auto fail = [&](const std::string& msg) {
    if (error)
    {
      *error = msg;
    }
    return false;
  };
  if (!(config.resolution_ > 0.0f) || !(config.obstacle_max_height_ > config.obstacle_min_height_))
  {
    return fail("invalid configuration (resolution must be > 0, obstacle_max_height > obstacle_min_height)");
  }
  Map2DBuilder builder(config);
  // Pass 1: ground points and keyframe positions
  for (const auto& f : files)
  {
    std::vector<KeyframeClouds> clouds;
    if (!KeyframeCloudStore::readFile(f, clouds))
    {
      return fail("cannot read " + f);
    }
    for (const auto& c : clouds)
    {
      const auto it = poses.find(c.id_);
      if (it == poses.end())
      {
        continue;
      }
      const Eigen::Isometry3f& T = it->second;
      builder.addTrajectory(T.translation().x(), T.translation().y());
      for (const auto& p : c.ground_)
      {
        builder.addGround(T * Eigen::Vector3f(p.x_, p.y_, p.z_));
      }
    }
  }
  if (!builder.finishGround())
  {
    return fail("no ground points and no keyframe with a pose");
  }
  // Pass 2: everything else
  for (const auto& f : files)
  {
    std::vector<KeyframeClouds> clouds;
    if (!KeyframeCloudStore::readFile(f, clouds))
    {
      return fail("cannot read " + f);
    }
    for (const auto& c : clouds)
    {
      const auto it = poses.find(c.id_);
      if (it == poses.end())
      {
        continue;
      }
      const Eigen::Isometry3f& T = it->second;
      for (const auto* v : { &c.dense_corners_, &c.dense_surfaces_, &c.dense_outliers_ })
      {
        for (const auto& p : *v)
        {
          builder.addObstacleCandidate(T * p);
        }
      }
      for (const auto& f2 : c.corners_)
      {
        builder.addObstacleCandidate(T * Eigen::Vector3f(f2.pos_.x_, f2.pos_.y_, f2.pos_.z_));
      }
      for (const auto& f2 : c.planars_)
      {
        builder.addObstacleCandidate(T * Eigen::Vector3f(f2.pos_.x_, f2.pos_.y_, f2.pos_.z_));
      }
    }
  }
  map = builder.build();
  return true;
}

}  // namespace vineslam_core
