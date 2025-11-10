#include <vineslam_core/data_structures/geometry/tf.h>

namespace vineslam_core
{

Tf::Tf()
{
  R_array_ = { 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f };
  t_array_ = { 0.f, 0.f, 0.f };
}

Tf::Tf(const std::array<float, 9>& m_R, const std::array<float, 3>& m_t)
{
  R_array_ = m_R;
  t_array_ = m_t;
}

Tf Tf::inverse()
{
  std::array<float, 9> R_inverse = transposeRotation();
  std::array<float, 3> t_inverse{};
  t_inverse[0] = R_inverse[0] * (-t_array_[0]) + R_inverse[1] * (-t_array_[1]) + R_inverse[2] * (-t_array_[2]);
  t_inverse[1] = R_inverse[3] * (-t_array_[0]) + R_inverse[4] * (-t_array_[1]) + R_inverse[5] * (-t_array_[2]);
  t_inverse[2] = R_inverse[6] * (-t_array_[0]) + R_inverse[7] * (-t_array_[1]) + R_inverse[8] * (-t_array_[2]);

  return Tf(R_inverse, t_inverse);
}

std::array<float, 9> Tf::transposeRotation()
{
  return { R_array_[0], R_array_[3], R_array_[6], R_array_[1], R_array_[4], R_array_[7], R_array_[2], R_array_[5], R_array_[8] };
}

Tf Tf::operator*(const Tf& m_tf)
{
  std::array<float, 9> m_R{};
  std::array<float, 3> m_t{};

  m_R[0] = R_array_[0] * m_tf.R_array_[0] + R_array_[1] * m_tf.R_array_[3] + R_array_[2] * m_tf.R_array_[6];
  m_R[1] = R_array_[0] * m_tf.R_array_[1] + R_array_[1] * m_tf.R_array_[4] + R_array_[2] * m_tf.R_array_[7];
  m_R[2] = R_array_[0] * m_tf.R_array_[2] + R_array_[1] * m_tf.R_array_[5] + R_array_[2] * m_tf.R_array_[8];

  m_R[3] = R_array_[3] * m_tf.R_array_[0] + R_array_[4] * m_tf.R_array_[3] + R_array_[5] * m_tf.R_array_[6];
  m_R[4] = R_array_[3] * m_tf.R_array_[1] + R_array_[4] * m_tf.R_array_[4] + R_array_[5] * m_tf.R_array_[7];
  m_R[5] = R_array_[3] * m_tf.R_array_[2] + R_array_[4] * m_tf.R_array_[5] + R_array_[5] * m_tf.R_array_[8];

  m_R[6] = R_array_[6] * m_tf.R_array_[0] + R_array_[7] * m_tf.R_array_[3] + R_array_[8] * m_tf.R_array_[6];
  m_R[7] = R_array_[6] * m_tf.R_array_[1] + R_array_[7] * m_tf.R_array_[4] + R_array_[8] * m_tf.R_array_[7];
  m_R[8] = R_array_[6] * m_tf.R_array_[2] + R_array_[7] * m_tf.R_array_[5] + R_array_[8] * m_tf.R_array_[8];

  m_t[0] = R_array_[0] * m_tf.t_array_[0] + R_array_[1] * m_tf.t_array_[1] + R_array_[2] * m_tf.t_array_[2] + t_array_[0];
  m_t[1] = R_array_[3] * m_tf.t_array_[0] + R_array_[4] * m_tf.t_array_[1] + R_array_[5] * m_tf.t_array_[2] + t_array_[1];
  m_t[2] = R_array_[6] * m_tf.t_array_[0] + R_array_[7] * m_tf.t_array_[1] + R_array_[8] * m_tf.t_array_[2] + t_array_[2];

  return Tf(m_R, m_t);
}

Tf Tf::unitary()
{
  return Tf({ 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f }, { 0.f, 0.f, 0.f });
}

}  // namespace vineslam_core
