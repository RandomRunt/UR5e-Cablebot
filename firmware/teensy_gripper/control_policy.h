#pragma once
#include <stdint.h>
#include <math.h>

inline bool limitsValid(bool enabled, bool shuntVerified, float shunt,
                        uint16_t lo, uint16_t hi, float amps, float minV, float maxV,
                        uint32_t duration) {
  return enabled && shuntVerified && isfinite(shunt) && shunt > 0 &&
    lo >= 500 && hi <= 2500 && lo < hi && isfinite(amps) && amps > 0 &&
    isfinite(minV) && isfinite(maxV) && minV > 0 && maxV > minV && maxV <= 26 &&
    duration >= 20 && duration <= 2000;
}
inline bool electricalHealthy(bool valid, float current, float busV,
                              float maxA, float minV, float maxV) {
  return valid && isfinite(current) && isfinite(busV) &&
    fabsf(current) < maxA && busV >= minV && busV <= maxV;
}
inline bool elapsed(uint32_t now, uint32_t start, uint32_t duration) {
  return uint32_t(now - start) >= duration;  // millis() rollover-safe.
}
