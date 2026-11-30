#include "../src/modules/compassmath.h"
#include "../src/modules/takretry.h"
#include "../src/modules/utctime.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>

static void checkAngle(float actual, float expected, float tolerance = 0.01f) {
  float error = CompassMath::normalize(actual - expected + 180.0f) - 180.0f;
  assert(std::fabs(error) <= tolerance);
}

static void checkTilt(float heading, float roll, float pitch) {
  constexpr float pi = 3.14159265358979323846f;
  const float a = heading * pi / 180.0f;
  const float r = roll * pi / 180.0f;
  const float p = pitch * pi / 180.0f;
  const float x = 25.0f * std::cos(a), y = 25.0f * std::sin(a), z = 40.0f;
  const float mx = std::cos(p) * x - std::sin(p) * z;
  const float my = std::sin(r) * std::sin(p) * x + std::cos(r) * y +
                   std::sin(r) * std::cos(p) * z;
  const float mz = std::cos(r) * std::sin(p) * x - std::sin(r) * y +
                   std::cos(r) * std::cos(p) * z;
  float actual = 0;
  assert(CompassMath::magneticHeading(mx, my, mz, r, p, actual));
  checkAngle(actual, heading);
}

int main() {
  for (float heading : {0.0f, 90.0f, 180.0f, 270.0f, 359.9f}) {
    checkTilt(heading, 0, 0);
    checkTilt(heading, 35, 0);
    checkTilt(heading, 0, -40);
    checkTilt(heading, -35, 40);
  }
  float result;
  assert(!CompassMath::magneticHeading(0, 0, 0, 0, 0, result));
  assert(!CompassMath::magneticHeading(0, 0, 10, 0, 0, result));
  assert(!CompassMath::magneticHeading(NAN, 1, 1, 0, 0, result));
  constexpr float degrees = 3.14159265358979323846f / 180.0f;
  checkAngle(CompassMath::trueHeading(359.0f, 0.0f, 3 * degrees), 2.0f);
  checkAngle(CompassMath::trueHeading(1.0f, 0.0f, -3 * degrees), 358.0f);
  checkAngle(CompassMath::trueHeading(127.0f, CompassMath::normalize(-127.0f),
                                     3 * degrees), 3.0f);
  checkAngle(CompassMath::normalize(1.0f - 359.0f), 2.0f);
  checkAngle(CompassMath::normalize(359.0f - 1.0f), 358.0f);
  checkAngle(CompassMath::normalize(42.0f - 42.0f), 0.0f);

  int64_t epoch;
  assert(UtcTime::epoch(1970, 1, 1, 0, 0, 0, epoch) && epoch == 0);
  assert(UtcTime::epoch(2020, 2, 29, 12, 34, 56, epoch) && epoch == 1582979696LL);
  assert(!UtcTime::epoch(2021, 2, 29, 0, 0, 0, epoch));
  assert(!UtcTime::epoch(2020, 13, 1, 0, 0, 0, epoch));

  assert(!TakRetry::due(UINT32_MAX - 5, 5));
  assert(TakRetry::due(5, 5));
  assert(TakRetry::due(6, 5));
  assert(!TakRetry::expired(4, UINT32_MAX - 5, 11));
  assert(TakRetry::expired(5, UINT32_MAX - 5, 11));
  assert(!TakRetry::expired(100, 1, 0));
  assert(TakRetry::nextDelay(5000, 300000, 1.5f) == 7500);
  assert(TakRetry::nextDelay(250000, 300000, 1.5f) == 300000);
  std::puts("Compass, UTC, and retry tests passed");
}
