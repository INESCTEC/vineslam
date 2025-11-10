#pragma once
#include <cmath>
#include <vineslam_core/utils/constants.h>

namespace vineslam_core
{
namespace math_utils
{
// Normalize angle between -PI and PI
constexpr double normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// Float equality check
constexpr bool isEqual(float f1, float f2, float epsilon = constants::EPSILON)
{
  return std::abs(f1 - f2) < epsilon;
}
}  // namespace math_utils
}  // namespace vineslam_core
