/**
 * @file correspondence_builder.cpp
 * @brief Scan-to-map plane/line correspondences (see correspondence_builder.h)
 */

#include <vineslam_core/algorithms/localization/measurement_models/correspondence_builder.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace vineslam_core
{

namespace
{

constexpr int MAX_NEIGHBOURS = 32;

// The k nearest map points, as offsets from the query in the node frame
struct Neighbours
{
  Neighbours(int k, float max_dist) : k_(std::clamp(k, 1, MAX_NEIGHBOURS)), max_sq_(max_dist * max_dist)
  {
  }

  void add(const Point& p, const Point& q)
  {
    const Eigen::Vector3f d(p.x_ - q.x_, p.y_ - q.y_, p.z_ - q.z_);
    const float dist_sq = d.squaredNorm();
    if (dist_sq >= max_sq_)
    {
      return;
    }
    if (n_ < k_)
    {
      dist_sq_[n_] = dist_sq;
      offset_[n_] = d;
      ++n_;
      return;
    }
    // Full: replace the farthest one
    int worst = 0;
    for (int i = 1; i < n_; ++i)
    {
      worst = dist_sq_[i] > dist_sq_[worst] ? i : worst;
    }
    if (dist_sq < dist_sq_[worst])
    {
      dist_sq_[worst] = dist_sq;
      offset_[worst] = d;
    }
  }

  int k_;
  int n_ = 0;
  float max_sq_;
  float dist_sq_[MAX_NEIGHBOURS];
  Eigen::Vector3f offset_[MAX_NEIGHBOURS];
};

// Rotation about z by -angle: node frame to map frame
inline Eigen::Vector3f nodeToMap(const Eigen::Vector3f& v, float angle)
{
  const float c = std::cos(angle), s = std::sin(angle);
  return Eigen::Vector3f(c * v.x() + s * v.y(), -s * v.x() + c * v.y(), v.z());
}

inline Eigen::Vector3f toMap(const Point& feature, const Tf& tf)
{
  const Point X = feature * tf;
  return Eigen::Vector3f(X.x_, X.y_, X.z_);
}

CorrespondenceKindStats& kindStats(CorrespondenceBuildStats& stats, FeatureKind kind)
{
  switch (kind)
  {
    case FeatureKind::CORNER:
      return stats.corners_;
    case FeatureKind::PLANAR:
      return stats.planars_;
    default:
      return stats.ground_;
  }
}

float percentile(std::vector<float>& v, float q)
{
  if (v.empty())
  {
    return 0.0f;
  }
  const size_t i = std::min(v.size() - 1, static_cast<size_t>(q * static_cast<float>(v.size() - 1) + 0.5f));
  std::nth_element(v.begin(), v.begin() + i, v.end());
  return v[i];
}

}  // namespace

float GeometricCorrespondence::residual(const Tf& tf) const
{
  const Eigen::Vector3f d = toMap(feature_, tf) - point_;
  if (type_ == PrimitiveType::PLANE_FIT)
  {
    return direction_.dot(d);
  }
  return (d - direction_.dot(d) * direction_).norm();
}

float robustCost(const std::vector<GeometricCorrespondence>& correspondences, const Tf& tf, const RobustCostConfig& config, size_t& used)
{
  const float c2 = config.kernel_scale_ * config.kernel_scale_;
  const float sigma_sensor2 = config.sigma_sensor_ * config.sigma_sensor_;
  float cost = 0.0f;
  used = 0;
  for (const auto& corr : correspondences)
  {
    if (corr.kind_ == FeatureKind::CORNER && !config.use_corners_)
    {
      continue;
    }
    const float r = corr.residual(tf);
    const float u2 = r * r / (sigma_sensor2 + corr.thickness_ * corr.thickness_);
    cost += 0.5f * c2 * std::log1p(u2 / c2);
    ++used;
  }
  return cost;
}

int CorrespondenceKindStats::rangeBand(const Point& feature_in_robot)
{
  const float r = std::hypot(feature_in_robot.x_, feature_in_robot.y_);
  return r < 3.0f ? 0 : r < 5.0f ? 1 : r < 10.0f ? 2 : r < 20.0f ? 3 : 4;
}

CorrespondenceBuilder::CorrespondenceBuilder(const CorrespondenceBuilderConfig& config) : config_(config)
{
}

MatchResult CorrespondenceBuilder::match(TopologicalMap& map, const Point& feature, FeatureKind kind, const Tf& tf, GeometricCorrespondence& out) const
{
  const Point X = feature * tf;
  float angle = 0.0f;
  if (!map.getNodeOrientation(X, angle))
  {
    return MatchResult::OUTSIDE_MAP;
  }

  Neighbours nn(config_.k_neighbours_, config_.max_neighbour_dist_);
  switch (kind)
  {
    case FeatureKind::CORNER:
      map.forEachCornerNear(X, config_.search_radius_cells_, [&](const Corner& f, const Point& q) {
        nn.add(f.pos_, q);
        return true;
      });
      break;
    case FeatureKind::PLANAR:
      map.forEachPlanarNear(X, config_.search_radius_cells_, [&](const Planar& f, const Point& q) {
        nn.add(f.pos_, q);
        return true;
      });
      break;
    case FeatureKind::GROUND:
      map.forEachGroundPointNear(X, config_.search_radius_cells_, [&](const Point& p, const Point& q) {
        nn.add(p, q);
        return true;
      });
      break;
  }
  if (nn.n_ < std::max(config_.min_neighbours_, 2))
  {
    return MatchResult::FEW_NEIGHBOURS;
  }

  // PCA of the neighbours (node frame, relative to the query)
  Eigen::Vector3f mean = Eigen::Vector3f::Zero();
  for (int i = 0; i < nn.n_; ++i)
  {
    mean += nn.offset_[i];
  }
  mean /= static_cast<float>(nn.n_);
  Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
  for (int i = 0; i < nn.n_; ++i)
  {
    const Eigen::Vector3f d = nn.offset_[i] - mean;
    cov += d * d.transpose();
  }
  cov /= static_cast<float>(nn.n_);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig(cov);
  const Eigen::Vector3f lambda = eig.eigenvalues().cwiseMax(0.0f);  // ascending

  out.feature_ = feature;
  out.kind_ = kind;
  if (kind == FeatureKind::CORNER)
  {
    out.type_ = PrimitiveType::LINE_FIT;
    out.thickness_ = std::sqrt(lambda(0) + lambda(1));
    const float extent = std::sqrt(lambda(2));
    if (extent < config_.min_extent_)
    {
      return MatchResult::DEGENERATE;
    }
    if (out.thickness_ > config_.max_line_thickness_ || out.thickness_ > config_.max_thickness_ratio_ * extent)
    {
      return MatchResult::TOO_THICK;
    }
    out.direction_ = nodeToMap(eig.eigenvectors().col(2), angle).normalized();
  }
  else
  {
    out.type_ = PrimitiveType::PLANE_FIT;
    out.thickness_ = std::sqrt(lambda(0));
    const float extent = std::sqrt(lambda(1));
    if (nn.n_ < 3 || extent < config_.min_extent_)
    {
      return MatchResult::DEGENERATE;
    }
    if (out.thickness_ > config_.max_plane_thickness_ || out.thickness_ > config_.max_thickness_ratio_ * extent)
    {
      return MatchResult::TOO_THICK;
    }
    out.direction_ = nodeToMap(eig.eigenvectors().col(0), angle).normalized();
  }
  out.point_ = Eigen::Vector3f(X.x_, X.y_, X.z_) + nodeToMap(mean, angle);
  return MatchResult::MATCHED;
}

void CorrespondenceBuilder::build(TopologicalMap& map, const Tf& tf, const std::vector<Corner>& corners, const std::vector<Planar>& planars, const std::vector<Point>& ground_points, std::vector<GeometricCorrespondence>& out,
                                  CorrespondenceBuildStats* stats) const
{
  out.clear();
  out.reserve(corners.size() + planars.size() + ground_points.size());
  CorrespondenceBuildStats local;
  std::vector<float> thickness[3];

  auto process = [&](const Point& feature, FeatureKind kind) {
    CorrespondenceKindStats& s = kindStats(local, kind);
    ++s.queried_;
    const int band = CorrespondenceKindStats::rangeBand(feature);
    ++s.queried_by_range_[band];
    GeometricCorrespondence c;
    switch (match(map, feature, kind, tf, c))
    {
      case MatchResult::MATCHED:
        ++s.matched_;
        ++s.matched_by_range_[band];
        thickness[static_cast<int>(kind)].push_back(c.thickness_);
        out.push_back(c);
        break;
      case MatchResult::OUTSIDE_MAP:
        ++s.outside_map_;
        break;
      case MatchResult::FEW_NEIGHBOURS:
        ++s.few_neighbours_;
        ++s.few_neighbours_by_range_[band];
        break;
      case MatchResult::DEGENERATE:
        ++s.degenerate_;
        break;
      case MatchResult::TOO_THICK:
        ++s.too_thick_;
        ++s.too_thick_by_range_[band];
        break;
    }
  };
  for (const auto& c : corners)
  {
    process(c.pos_, FeatureKind::CORNER);
  }
  for (const auto& p : planars)
  {
    process(p.pos_, FeatureKind::PLANAR);
  }
  for (const auto& g : ground_points)
  {
    process(g, FeatureKind::GROUND);
  }

  if (stats)
  {
    local.corners_.median_thickness_ = percentile(thickness[0], 0.5f);
    local.planars_.median_thickness_ = percentile(thickness[1], 0.5f);
    local.ground_.median_thickness_ = percentile(thickness[2], 0.5f);
    *stats = local;
  }
}

AssociationCheckStats CorrespondenceBuilder::checkAssociations(TopologicalMap& map, const std::vector<GeometricCorrespondence>& correspondences, const std::vector<Particle>& particles, size_t max_features) const
{
  AssociationCheckStats stats;
  if (correspondences.empty() || particles.empty() || max_features == 0)
  {
    return stats;
  }
  const float cos_agree = std::cos(config_.agree_angle_deg_ * static_cast<float>(M_PI) / 180.0f);
  const size_t n = std::min(max_features, correspondences.size());
  std::vector<float> residual_diff;
  residual_diff.reserve(n * particles.size());

  for (size_t s = 0; s < n; ++s)
  {
    const GeometricCorrespondence& ref = correspondences[s * correspondences.size() / n];
    const int kind = static_cast<int>(ref.kind_);
    ++stats.features_;
    for (const auto& particle : particles)
    {
      ++stats.pairs_;
      ++stats.pairs_by_kind_[kind];
      GeometricCorrespondence own;
      if (match(map, ref.feature_, ref.kind_, particle.transform_, own) != MatchResult::MATCHED)
      {
        ++stats.particle_failed_;
        ++stats.failed_by_kind_[kind];
        continue;
      }
      residual_diff.push_back(std::abs(std::abs(ref.residual(particle.transform_)) - std::abs(own.residual(particle.transform_))));

      const bool same_orientation = std::abs(ref.direction_.dot(own.direction_)) >= cos_agree;
      const Eigen::Vector3f d = own.point_ - ref.point_;
      const float offset = ref.type_ == PrimitiveType::PLANE_FIT ? std::abs(ref.direction_.dot(d)) : (d - ref.direction_.dot(d) * ref.direction_).norm();
      if (same_orientation && offset <= config_.agree_offset_)
      {
        ++stats.agree_;
        ++stats.agree_by_kind_[kind];
      }
      else
      {
        ++stats.differ_;
      }
    }
  }
  stats.residual_diff_p50_ = percentile(residual_diff, 0.5f);
  stats.residual_diff_p95_ = percentile(residual_diff, 0.95f);
  stats.residual_diff_max_ = residual_diff.empty() ? 0.0f : *std::max_element(residual_diff.begin(), residual_diff.end());
  return stats;
}

}  // namespace vineslam_core
