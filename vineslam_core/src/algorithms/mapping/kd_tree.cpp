/**
 * @file kd_tree.cpp
 * @brief Static 3D kd-tree (see kd_tree.h)
 */

#include <vineslam_core/algorithms/mapping/kd_tree.h>

#include <algorithm>
#include <numeric>
#include <queue>
#include <utility>

namespace vineslam_core
{

namespace
{
constexpr size_t LEAF_SIZE = 12;
}  // namespace

void KdTree3::build(const std::vector<Eigen::Vector3f>& points)
{
  points_ = points;
  order_.resize(points_.size());
  std::iota(order_.begin(), order_.end(), 0);
  nodes_.clear();
  nodes_.reserve(2 * points_.size() / LEAF_SIZE + 1);
  if (!points_.empty())
  {
    buildNode(0, points_.size());
  }
}

int KdTree3::buildNode(size_t begin, size_t end)
{
  const int id = static_cast<int>(nodes_.size());
  nodes_.emplace_back();
  nodes_[id].begin_ = begin;
  nodes_[id].end_ = end;
  if (end - begin <= LEAF_SIZE)
  {
    return id;
  }
  // Split at the median of the axis with the largest extent
  Eigen::Vector3f lo = points_[order_[begin]], hi = lo;
  for (size_t i = begin + 1; i < end; ++i)
  {
    lo = lo.cwiseMin(points_[order_[i]]);
    hi = hi.cwiseMax(points_[order_[i]]);
  }
  int axis = 0;
  (hi - lo).maxCoeff(&axis);
  const size_t mid = begin + (end - begin) / 2;
  std::nth_element(order_.begin() + begin, order_.begin() + mid, order_.begin() + end, [&](size_t a, size_t b) { return points_[a][axis] < points_[b][axis]; });
  nodes_[id].axis_ = axis;
  nodes_[id].split_ = points_[order_[mid]][axis];
  const int left = buildNode(begin, mid);
  const int right = buildNode(mid, end);
  nodes_[id].left_ = left;
  nodes_[id].right_ = right;
  return id;
}

size_t KdTree3::knn(const Eigen::Vector3f& query, size_t k, std::vector<size_t>& indices, std::vector<float>& sq_distances) const
{
  indices.clear();
  sq_distances.clear();
  if (points_.empty() || k == 0)
  {
    return 0;
  }
  // Max-heap of the k best (squared distance, index)
  std::priority_queue<std::pair<float, size_t>> best;
  auto visit = [&](auto&& self, int id) -> void {
    const Node& n = nodes_[id];
    if (n.axis_ < 0)
    {
      for (size_t i = n.begin_; i < n.end_; ++i)
      {
        const size_t p = order_[i];
        const float d = (points_[p] - query).squaredNorm();
        if (best.size() < k)
        {
          best.emplace(d, p);
        }
        else if (d < best.top().first)
        {
          best.pop();
          best.emplace(d, p);
        }
      }
      return;
    }
    const float diff = query[n.axis_] - n.split_;
    const int near = diff < 0.0f ? n.left_ : n.right_;
    const int far = diff < 0.0f ? n.right_ : n.left_;
    self(self, near);
    if (best.size() < k || diff * diff < best.top().first)
    {
      self(self, far);
    }
  };
  visit(visit, 0);
  const size_t found = best.size();
  indices.resize(found);
  sq_distances.resize(found);
  for (size_t i = found; i-- > 0;)
  {
    sq_distances[i] = best.top().first;
    indices[i] = best.top().second;
    best.pop();
  }
  return found;
}

}  // namespace vineslam_core
