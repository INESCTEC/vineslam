#include <vineslam_core/algorithms/odometry/transform_accumulator.h>
#include <iostream>

namespace vineslam_core
{

TransformAccumulator::TransformAccumulator() : accumulated_(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f), last_increment_(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f), increment_count_(0), initialized_(false)
{
  std::cout << "[TransformAccumulator] Initialized at identity pose" << std::endl;
}

// void TransformAccumulator::addIncrement(const Pose& increment)
// {
//   // Store the increment for velocity model
//   last_increment_ = increment;
//
//   // Compose with accumulated transform
//   if (!initialized_)
//   {
//     // First increment becomes the accumulated pose
//     accumulated_ = increment;
//     initialized_ = true;
//   }
//   else
//   {
//     // Compose: T_new = T_accumulated * T_increment
//     Pose prev_accumulated = accumulated_;
//     accumulated_ = composePoses(accumulated_, increment);
//
//     // Debug: verify composition is reasonable
//     float delta_x = std::abs(accumulated_.x_ - prev_accumulated.x_);
//     float delta_y = std::abs(accumulated_.y_ - prev_accumulated.y_);
//
//     if (delta_x > 10.0f || delta_y > 10.0f)
//     {
//       std::cout << "[TransformAccumulator] WARNING: Large jump detected!" << std::endl;
//       std::cout << "  Previous: [" << prev_accumulated.x_ << ", " << prev_accumulated.y_ << ", " << prev_accumulated.Y_ << "]" << std::endl;
//       std::cout << "  Increment: [" << increment.x_ << ", " << increment.y_ << ", " << increment.Y_ << "]" << std::endl;
//       std::cout << "  New: [" << accumulated_.x_ << ", " << accumulated_.y_ << ", " << accumulated_.Y_ << "]" << std::endl;
//     }
//   }
//
//   // Normalize angles to prevent wraparound issues
//   accumulated_.normalize();
//
//   increment_count_++;
// }

void AccumulateRotation(float cx, float cy, float cz, float lx, float ly, float lz, float& ox, float& oy, float& oz)
{
  // Estimate sin(rx)
  float srx = cos(lx) * cos(cx) * sin(ly) * sin(cz) - cos(cx) * cos(cz) * sin(lx) - cos(lx) * cos(ly) * sin(cx);
  ox = -asin(srx);  // Resulting roll

  // Compute pitch
  float srycrx = sin(lx) * (cos(cy) * sin(cz) - cos(cz) * sin(cx) * sin(cy)) + cos(lx) * sin(ly) * (cos(cy) * cos(cz) + sin(cx) * sin(cy) * sin(cz)) + cos(lx) * cos(ly) * cos(cx) * sin(cy);
  float crycrx = cos(lx) * cos(ly) * cos(cx) * cos(cy) - cos(lx) * sin(ly) * (cos(cz) * sin(cy) - cos(cy) * sin(cx) * sin(cz)) - sin(lx) * (sin(cy) * sin(cz) + cos(cy) * cos(cz) * sin(cx));
  oy = atan2(srycrx / cos(ox), crycrx / cos(ox));  // Resulting pitch

  // Compute yaw
  float srzcrx = sin(cx) * (cos(lz) * sin(ly) - cos(ly) * sin(lx) * sin(lz)) + cos(cx) * sin(cz) * (cos(ly) * cos(lz) + sin(lx) * sin(ly) * sin(lz)) + cos(lx) * cos(cx) * cos(cz) * sin(lz);
  float crzcrx = cos(lx) * cos(lz) * cos(cx) * cos(cz) - cos(cx) * sin(cz) * (cos(ly) * sin(lz) - cos(lz) * sin(lx) * sin(ly)) - sin(cx) * (sin(ly) * sin(lz) + cos(ly) * cos(lz) * sin(lx));
  oz = atan2(srzcrx / cos(ox), crzcrx / cos(ox));  // Resulting yaw
}

void TransformAccumulator::addIncrement(const Pose& increment)
{
  // Guardar incremento para velocity model
  last_increment_ = increment;

  if (!initialized_)
  {
    // Primeiro incremento define pose inicial
    accumulated_ = increment;
    initialized_ = true;
  }
  else
  {
    // === Integração à semelhança de FeatureAssociation::integrateTransformation ===
    float rx, ry, rz, tx, ty, tz;

    // Acumular rotações RPY (não comutativas!)
    AccumulateRotation(accumulated_.R_, accumulated_.P_, accumulated_.Y_, -increment.R_, -increment.P_, -increment.Y_, rx, ry, rz);

    // Aplicar rotação inversa às translações do incremento
    float x1 = cos(rz) * (increment.x_) - sin(rz) * (increment.y_);
    float y1 = sin(rz) * (increment.x_) + cos(rz) * (increment.y_);
    float z1 = increment.z_;

    float x2 = x1;
    float y2 = cos(rx) * y1 - sin(rx) * z1;
    float z2 = sin(rx) * y1 + cos(rx) * z1;

    // Translação acumulada
    tx = accumulated_.x_ - (cos(ry) * x2 + sin(ry) * z2);
    ty = accumulated_.y_ - y2;
    tz = accumulated_.z_ - (-sin(ry) * x2 + cos(ry) * z2);

    accumulated_.R_ = rx;
    accumulated_.P_ = ry;
    accumulated_.Y_ = rz;
    accumulated_.x_ = tz;
    accumulated_.y_ = tx;
    accumulated_.z_ = ty;
  }

  // Normalizar ângulos
  accumulated_.normalize();

  increment_count_++;
}

Pose TransformAccumulator::getAccumulated() const
{
  return accumulated_;
}

Pose TransformAccumulator::getLastIncrement() const
{
  return last_increment_;
}

void TransformAccumulator::reset()
{
  accumulated_ = Pose(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  last_increment_ = Pose(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  increment_count_ = 0;
  initialized_ = false;
}

bool TransformAccumulator::isInitialized() const
{
  return initialized_;
}

size_t TransformAccumulator::getIncrementCount() const
{
  return increment_count_;
}

Pose TransformAccumulator::composePoses(const Pose& p1, const Pose& p2) const
{
  // Convert poses to transformation matrices
  Tf t1 = p1.toTf();
  Tf t2 = p2.toTf();

  // Compose transformations: T_result = T1 * T2
  Tf t_result = t1 * t2;

  // Convert back to pose representation
  Pose result(t_result.R_array_, t_result.t_array_);

  return result;
}

}  // namespace vineslam_core
