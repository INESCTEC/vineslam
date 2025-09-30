#include <vineslam_core/algorithms/localization/measurement_models/measurement_model_base.h>

#include <cmath>

namespace vineslam_core
{

float MeasurementModelBase::computeGaussianWeight(float error, float sigma)
{
  if (sigma <= 0.0f)
  {
    return 1.0f;
  }

  float normalized_error = error / sigma;
  return std::exp(-0.5f * normalized_error * normalized_error);
}

float MeasurementModelBase::normalizeAngleDifference(float angle_diff)
{
  while (angle_diff > M_PI)
  {
    angle_diff -= 2.0f * M_PI;
  }
  while (angle_diff < -M_PI)
  {
    angle_diff += 2.0f * M_PI;
  }
  return angle_diff;
}

bool MeasurementModelBase::isValidValue(float value)
{
  return std::isfinite(value) && !std::isnan(value);
}

}  // namespace vineslam_core
