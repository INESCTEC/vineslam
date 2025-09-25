#include <vineslam_core/data_structures/features/feature.h>

namespace vineslam_core
{

// ===== Feature =================================================================

Feature::Feature(const Point& m_pos) : pos_(m_pos)
{
}

Feature::Feature(const int& m_id, const Point& m_pos) : id_(m_id), pos_(m_pos)
{
}

bool Feature::operator==(const Feature& m_feature) const
{
  return m_feature.pos_ == pos_;
}

// ===== Corner ==================================================================

Corner::Corner(const Point& l_pt, const int& l_which_plane, const int& l_id)
{
  pos_ = l_pt;
  which_plane_ = l_which_plane;
  id_ = l_id;
  n_observations_ = 0;
}

// ===== Planar ==================================================================

Planar::Planar(const Point& l_pt, const int& l_which_plane, const int& l_id)
{
  pos_ = l_pt;
  which_plane_ = l_which_plane;
  id_ = l_id;
  n_observations_ = 0;
}

// ===== PlanePoint ==============================================================

PlanePoint::PlanePoint(const Point& l_pt, const int& l_which_plane)
{
  pos_ = l_pt;
  which_plane_ = l_which_plane;
}

PlanePoint::PlanePoint(const Corner& l_corner)
{
  pos_ = l_corner.pos_;
  which_plane_ = l_corner.which_plane_;
}

// ===== Plane ===================================================================

Plane::Plane(const float& l_a, const float& l_b, const float& l_c, const float& l_d, const std::vector<Point>& l_points) : a_(l_a), b_(l_b), c_(l_c), d_(l_d), points_(l_points)
{
  setLocalRefFrame();
}

void Plane::setLocalRefFrame()
{
  Point p0(0, 0, 0);
  for (const auto& pt : points_)
  {
    p0.y_ += pt.y_;
    p0.z_ += pt.z_;
  }
  p0.y_ /= static_cast<float>(points_.size());
  p0.z_ /= static_cast<float>(points_.size());
  p0.x_ = (-b_ * p0.y_ - c_ * p0.z_ - d_) / a_;

  Point p1(0, 0, 0);
  p1.y_ = points_[0].y_;
  p1.z_ = points_[0].z_;
  p1.x_ = (-b_ * p1.y_ - c_ * p1.z_ - d_) / a_;

  Vec n(p1, p0);
  Vec a(a_, b_, c_);
  Vec s = a.cross(n);

  n.normalize();
  a.normalize();
  s.normalize();

  local_ref_.R_array_ = { n.x_, s.x_, a.x_, n.y_, s.y_, a.y_, n.z_, s.z_, a.z_ };
  local_ref_.t_array_ = { p0.x_, p0.y_, p0.z_ };
  inv_local_ref_ = local_ref_.inverse();
}

float Plane::point2Plane(const Point& point) const
{
  auto norm = std::sqrt(a_ * a_ + b_ * b_ + c_ * c_);
  return std::fabs(a_ * point.x_ + b_ * point.y_ + c_ * point.z_ + d_) / norm;
}

// ===== SemiPlane ===============================================================

SemiPlane::SemiPlane(const Plane& l_plane, const std::vector<Point>& l_extremas)
{
  a_ = l_plane.a_;
  b_ = l_plane.b_;
  c_ = l_plane.c_;
  d_ = l_plane.d_;
  points_ = l_plane.points_;
  centroid_ = l_plane.centroid_;
  local_ref_ = l_plane.local_ref_;
  extremas_ = l_extremas;
  n_correspondences_ = 0;
  n_occurences_ = 0;
  transformAndSetArea();
}

void SemiPlane::setArea()
{
  float a = 0;

  for (size_t i = 1; i < extremas_.size(); i++)
  {
    Point pe = extremas_[i - 1];
    Point ce = extremas_[i];

    a += (pe.x_ * ce.y_ - pe.y_ * ce.x_);
  }

  area_ = std::fabs(a / 2);
}

void SemiPlane::transformAndSetArea()
{
  std::vector<Point> extremas;
  for (const auto& extrema : extremas_)
  {
    Point p = extrema * local_ref_;
    p.z_ = 0;
    extremas.push_back(p);
  }

  float a = 0;
  for (size_t i = 1; i < extremas.size(); i++)
  {
    Point pe = extremas[i - 1];
    Point ce = extremas[i];
    a += (pe.x_ * ce.y_ - pe.y_ * ce.x_);
  }

  area_ = std::fabs(a / 2);
}

}  // namespace vineslam_core
