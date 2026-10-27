/**
 * @file kd_tree.h
 * @brief Static 3D kd-tree with exact k-nearest-neighbour search (LeGO-LOAM-like local map)
 */

#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace vineslam_core
{

/**
 * @class KdTree3
 * @brief Exact k-nearest neighbours over a fixed set of 3D points (rebuilt, not updated)
 */
class KdTree3
{
public:
  /** @brief Builds the tree over a copy of the points (previous contents discarded) */
  void build(const std::vector<Eigen::Vector3f>& points);

  /**
   * @brief The k nearest points to the query, nearest first
   * @param indices Output: indices into the points given to build()
   * @param sq_distances Output: squared distances, ascending
   * @return Number of neighbours found (min(k, size()))
   */
  size_t knn(const Eigen::Vector3f& query, size_t k, std::vector<size_t>& indices, std::vector<float>& sq_distances) const;

  const std::vector<Eigen::Vector3f>& points() const
  {
    return points_;
  }

  size_t size() const
  {
    return points_.size();
  }

private:
  struct Node
  {
    size_t begin_ = 0, end_ = 0;  ///< Range of order_ in this node
    int axis_ = -1;               ///< Split axis; -1 for a leaf
    float split_ = 0.0f;
    int left_ = -1, right_ = -1;
  };

  int buildNode(size_t begin, size_t end);

  std::vector<Eigen::Vector3f> points_;
  std::vector<size_t> order_;  ///< Point indices, grouped by node
  std::vector<Node> nodes_;
};

}  // namespace vineslam_core
