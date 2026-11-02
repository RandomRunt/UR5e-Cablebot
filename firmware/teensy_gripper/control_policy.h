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

inline bool angleAllowed(float angle, float lo, float hi) {
  return isfinite(angle) && angle >= lo && angle <= hi;
}
inline bool anglesValid(float servoLo, float servoHi, float lo, float hi, float home) {
  return isfinite(servoLo) && isfinite(servoHi) && servoLo >= 0 &&
    servoHi > servoLo && isfinite(lo) && isfinite(hi) &&
    lo >= servoLo && hi <= servoHi && lo < hi && angleAllowed(home, lo, hi);
}
inline uint16_t anglePulse(float angle, float servoLo, float servoHi,
                           uint16_t pulseLo, uint16_t pulseHi) {
  return uint16_t(lroundf(pulseLo + (angle - servoLo) *
                        (pulseHi - pulseLo) / (servoHi - servoLo)));
}
inline bool commandConfigValid(bool enabled, bool useIna, bool shuntVerified,
    float shunt, uint16_t lo, uint16_t hi, float amps, float minV, float maxV,
    uint32_t duration) {
  if (!enabled || lo < 500 || hi > 2500 || lo >= hi ||
      duration < 20 || duration > 2000) return false;
  return !useIna || limitsValid(enabled, shuntVerified, shunt, lo, hi,
                               amps, minV, maxV, duration);
}
inline bool sensorReady(bool useIna, bool healthy, bool stale) {
  return !useIna || (healthy && !stale);
}

// Electrical contact heuristic only; does not distinguish cable/jam/end stop.
inline bool contactConfigValid(bool useIna, bool shuntVerified, float threshold,
    float maxCurrent, uint32_t ignoreMs, uint32_t sustainMs, uint32_t sampleMs,
    uint32_t commandMs) {
  return useIna && shuntVerified && isfinite(threshold) && threshold > 0 &&
    isfinite(maxCurrent) && threshold < maxCurrent && sampleMs > 0 && sampleMs <= 1000 &&
    ignoreMs >= sampleMs && sustainMs >= 2 * sampleMs &&
    uint64_t(ignoreMs) + sustainMs + sampleMs < commandMs;
}
class CurrentContactDetector {
  bool tracking = false, sampled = false;
  uint32_t aboveSince = 0, lastSample = 0;
 public:
  void reset() { tracking = sampled = false; }
  bool update(uint32_t now, uint32_t commandStart, bool healthy, float amps,
      float threshold, uint32_t ignoreMs, uint32_t sustainMs, uint32_t maxGapMs) {
    const bool gap = sampled && uint32_t(now - lastSample) > maxGapMs;
    lastSample = now; sampled = true;
    if (gap) tracking = false;
    if (!healthy || !isfinite(amps) || !isfinite(threshold) || threshold <= 0 ||
        !elapsed(now, commandStart, ignoreMs) || fabsf(amps) < threshold) {
      tracking = false; return false;
    }
    if (!tracking) { tracking = true; aboveSince = now; }
    return elapsed(now, aboveSince, sustainMs);
  }
};

// Mode selection never arms motion; enabled-sensor failure never falls back.
struct SensorModeState {
  bool selected = false, enabled = true, armed = false;
  bool select(bool requested, bool active) {
    if (active) return false;
    selected = true; enabled = requested; armed = false; return true;
  }
  bool rearm(bool active, bool configured, bool healthy) {
    if (!selected || active || !configured || !healthy) return false;
    armed = true; return true;
  }
  void disconnect() { selected = armed = false; }
};
