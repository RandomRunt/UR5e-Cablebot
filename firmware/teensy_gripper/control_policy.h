#pragma once
#include <stdint.h>
#include <math.h>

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
inline bool commandConfigValid(bool enabled, uint16_t lo, uint16_t hi, uint32_t duration) {
  return enabled && lo >= 500 && hi <= 2500 && lo < hi &&
    duration >= 20 && duration <= 2000;
}
inline bool sensorReady(bool useFsr, bool healthy, bool stale) {
  return !useFsr || (healthy && !stale);
}
inline bool contactConfigValid(bool useFsr, float threshold, uint32_t ignoreMs,
    uint32_t sustainMs, uint32_t sampleMs, uint32_t commandMs) {
  return useFsr && isfinite(threshold) && threshold > 0 && threshold < 4095 &&
    sampleMs > 0 && sampleMs <= 1000 && ignoreMs >= sampleMs &&
    sustainMs >= 2 * sampleMs && uint64_t(ignoreMs) + sustainMs + sampleMs < commandMs;
}
class ForceContactDetector {
  bool tracking = false, sampled = false;
  uint32_t aboveSince = 0, lastSample = 0;
 public:
  void reset() { tracking = sampled = false; }
  bool update(uint32_t now, uint32_t commandStart, bool healthy, float reading,
      float threshold, uint32_t ignoreMs, uint32_t sustainMs, uint32_t maxGapMs) {
    const bool gap = sampled && uint32_t(now - lastSample) > maxGapMs;
    lastSample = now; sampled = true;
    if (gap) tracking = false;
    if (!healthy || !isfinite(reading) || !isfinite(threshold) || threshold <= 0 ||
        !elapsed(now, commandStart, ignoreMs) || reading < threshold) {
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
