#pragma once
#include <cmath>

namespace vineslam_core
{
namespace constants
{
// Mathematical constants
constexpr float DEGREE_TO_RAD = static_cast<float>(M_PI / 180.0);
constexpr float RAD_TO_DEGREE = static_cast<float>(180.0 / M_PI);
constexpr float M_2PI = static_cast<float>(2.0 * M_PI);
constexpr float EPSILON = 1e-8f;
}  // namespace constants
}  // namespace vineslam_core
