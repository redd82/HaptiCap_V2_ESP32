#ifndef COMPASSMATH_H
#define COMPASSMATH_H

#include <math.h>

namespace CompassMath {

constexpr float kRadiansToDegrees = 57.29577951308232f;

inline float normalize(float degrees) {
  float result = fmodf(degrees, 360.0f);
  return result < 0.0f ? result + 360.0f : result;
}

// SensorFusion uses a right-handed sensor frame and standard roll/pitch angles.
inline bool magneticHeading(float mx, float my, float mz, float roll, float pitch,
                            float &heading) {
  if (!isfinite(mx) || !isfinite(my) || !isfinite(mz) ||
      !isfinite(roll) || !isfinite(pitch)) {
    return false;
  }
  const float cr = cosf(roll), sr = sinf(roll);
  const float cp = cosf(pitch), sp = sinf(pitch);
  const float x = mx * cp + my * sr * sp + mz * cr * sp;
  const float y = my * cr - mz * sr;
  const float fieldSquared = mx * mx + my * my + mz * mz;
  if (!isfinite(fieldSquared) || fieldSquared < 1e-12f ||
      x * x + y * y < fieldSquared * 1e-6f) {
    return false;
  }
  heading = normalize(atan2f(y, x) * kRadiansToDegrees);
  return true;
}

inline float trueHeading(float magnetic, float offset, float declinationRadians) {
  return normalize(magnetic + offset + declinationRadians * kRadiansToDegrees);
}

}  // namespace CompassMath

#endif
