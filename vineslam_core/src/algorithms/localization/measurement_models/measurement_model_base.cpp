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
  return std::atan2(std::sin(angle_diff), std::cos(angle_diff));
}

bool MeasurementModelBase::isValidValue(float value)
{
  return std::isfinite(value) && !std::isnan(value);
}

}  // namespace vineslam_core
