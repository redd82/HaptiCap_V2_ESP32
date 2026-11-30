#include "SensorFusion.h"
#include "../src/modules/compassmath.h"
#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
  const float roll = 25.0f * DEG_TO_RAD;
  const float pitch = -30.0f * DEG_TO_RAD;
  const float heading = 75.0f * DEG_TO_RAD;
  const float cr = std::cos(roll), sr = std::sin(roll);
  const float cp = std::cos(pitch), sp = std::sin(pitch);
  const float x = 25.0f * std::cos(heading);
  const float y = 25.0f * std::sin(heading);
  const float z = 40.0f;
  const float mx = cp * x - sp * z;
  const float my = sr * sp * x + cr * y + sr * cp * z;
  const float mz = cr * sp * x - sr * y + cr * cp * z;
  SF fusion;
  for (int i = 0; i < 6000; ++i) {
    fusion.MahonyUpdate(0, 0, 0, -sp, sr * cp, cr * cp, mx, my, mz, 0.01f);
  }
  assert(std::fabs(fusion.getRollRadians() - roll) < 0.01f);
  assert(std::fabs(fusion.getPitchRadians() - pitch) < 0.01f);
  float actual;
  assert(CompassMath::magneticHeading(mx, my, mz, fusion.getRollRadians(),
                                      fusion.getPitchRadians(), actual));
  assert(std::fabs(actual - 75.0f) < 1.0f);
  std::puts("SensorFusion tilt integration test passed");
}
