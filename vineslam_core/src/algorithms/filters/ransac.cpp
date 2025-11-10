#include <vineslam_core/algorithms/filters/ransac.h>

namespace vineslam_core
{

void Ransac::estimateNormal(const std::vector<Point>& points, float& a, float& b, float& c, float& d)
{
  if (points.empty())
  {
    a = b = c = d = 0.0f;
    return;
  }

  Eigen::MatrixXf data_mat(points.size(), 3);
  for (size_t i = 0; i < points.size(); i++)
  {
    data_mat.row(i) << points[i].x_, points[i].y_, points[i].z_;
  }

  Eigen::MatrixXf centered_mat = data_mat.rowwise() - data_mat.colwise().mean();
  Eigen::MatrixXf covariance_mat = centered_mat.adjoint() * centered_mat;

  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXf> eigen_solver(covariance_mat);
  const Eigen::MatrixXf& eigen_vectors = eigen_solver.eigenvectors();

  Vec normal(eigen_vectors.col(0)[0], eigen_vectors.col(0)[1], eigen_vectors.col(0)[2]);
  normal.normalize();

  Point avg_pt(0, 0, 0);
  for (const auto& pt : points)
  {
    avg_pt.x_ += pt.x_;
    avg_pt.y_ += pt.y_;
    avg_pt.z_ += pt.z_;
  }
  avg_pt.x_ /= points.size();
  avg_pt.y_ /= points.size();
  avg_pt.z_ /= points.size();

  a = normal.x_;
  b = normal.y_;
  c = normal.z_;
  d = -(a * avg_pt.x_ + b * avg_pt.y_ + c * avg_pt.z_);
}

bool Ransac::process(const std::vector<Point>& in_pts, Plane& out_plane, int max_iters, float dist_threshold, bool filter_distant_pts)
{
  std::vector<Point> pts;
  if (filter_distant_pts)
  {
    for (const auto& pt : in_pts)
      if (pt.norm3D() < 5.0f)
        pts.push_back(pt);
  }
  else
  {
    pts = in_pts;
  }

  if (pts.empty())
    return false;

  int max_idx = static_cast<int>(pts.size()) - 1;
  int min_idx = 0;
  int max_tries = 10;
  int c_max_inliers = 0;

  for (int i = 0; i < max_iters; i++)
  {
    std::vector<Point> l_pcl;
    int num_inliers = 0;

    bool found_valid_pts = false;
    int n = 0;
    int idx1, idx2, idx3;

    while (!found_valid_pts)
    {
      idx1 = std::rand() % (max_idx - min_idx + 1) + min_idx;
      idx2 = std::rand() % (max_idx - min_idx + 1) + min_idx;
      idx3 = std::rand() % (max_idx - min_idx + 1) + min_idx;

      if (idx1 != idx2 && idx1 != idx3 && idx2 != idx3)
        found_valid_pts = true;

      n++;
      if (n > max_tries)
        break;
    }

    if (!found_valid_pts)
      return false;

    Point pt1 = pts[idx1], pt2 = pts[idx2], pt3 = pts[idx3];
    Vec v1(pt2, pt1), v2(pt3, pt1), abc = v1.cross(v2);

    float l_a = abc.x_;
    float l_b = abc.y_;
    float l_c = abc.z_;
    float l_d = -(l_a * pt1.x_ + l_b * pt1.y_ + l_c * pt1.z_);

    for (const auto& l_pt : pts)
    {
      auto norm = std::sqrt(l_a * l_a + l_b * l_b + l_c * l_c);
      if (std::fabs(l_a * l_pt.x_ + l_b * l_pt.y_ + l_c * l_pt.z_ + l_d) / norm < dist_threshold)
      {
        l_pcl.push_back(l_pt);
        num_inliers++;
      }
    }

    if (num_inliers > c_max_inliers)
    {
      c_max_inliers = num_inliers;
      out_plane.points_ = l_pcl;
      out_plane.a_ = l_a;
      out_plane.b_ = l_b;
      out_plane.c_ = l_c;
      out_plane.d_ = l_d;
    }
  }

  float l_a, l_b, l_c, l_d;
  estimateNormal(out_plane.points_, l_a, l_b, l_c, l_d);
  out_plane.a_ = l_a;
  out_plane.b_ = l_b;
  out_plane.c_ = l_c;
  out_plane.d_ = l_d;

  return c_max_inliers > 0;
}

bool Ransac::process(const std::vector<Point>& in_pts, SemiPlane& out_plane, int max_iters, float dist_threshold)
{
  Plane l_plane;
  bool success = process(in_pts, l_plane, max_iters, dist_threshold);
  out_plane = SemiPlane(l_plane, {});
  return success;
}

}  // namespace vineslam_core
