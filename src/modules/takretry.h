#ifndef TAKRETRY_H
#define TAKRETRY_H

#include <stdint.h>

namespace TakRetry {
inline bool due(uint32_t now, uint32_t deadline) {
  return static_cast<int32_t>(now - deadline) >= 0;
}

inline bool expired(uint32_t now, uint32_t start, uint32_t duration) {
  return duration != 0 && static_cast<uint32_t>(now - start) >= duration;
}

inline uint32_t nextDelay(uint32_t current, uint32_t maximum, float multiplier) {
  const double next = static_cast<double>(current) * multiplier;
  if (next >= maximum || next <= current) return maximum;
  return static_cast<uint32_t>(next);
}
}

#endif
