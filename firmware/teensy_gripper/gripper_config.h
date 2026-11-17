#pragma once
#include <stdint.h>

namespace config {
constexpr uint8_t SERVO_PIN = 6;
// Teensy 4.1 A0 is digital pin 14. 3.3V -> FSR -> A0 -> 10k -> GND.
constexpr uint8_t FSR_PIN = 14;
constexpr uint16_t ADC_MAX = 4095; // Explicit 12-bit acquisition.
// Host selects FSR or explicit open-loop mode; selection never arms motion.
// Fill from the exact servo model, unloaded mechanism trials and PSU ratings.
// No servo pulses are sent until the configuration is explicitly enabled.
constexpr bool ACTUATION_ENABLED = true;
// Nominal SunFounder SF3218MG (20 kg, 270-degree) mapping; not measured calibration.
// Confirm exact model before use; existing gripper travel below is not expanded.
constexpr uint16_t MIN_PULSE_US = 500;
constexpr uint16_t MAX_PULSE_US = 2500;
// Pulse endpoints above correspond to these calibrated servo angles.
// Degrees are command coordinates, never measured angle or jaw position.
constexpr float SERVO_MIN_ANGLE_DEG = 0.0f;
constexpr float SERVO_MAX_ANGLE_DEG = 270.0f;  // SF3218MG nominal travel.
constexpr float MIN_GRIPPER_ANGLE_DEG = 0.0f;
constexpr float MAX_GRIPPER_ANGLE_DEG = 180.0f;
constexpr float HOME_ANGLE_DEG = 90.0f; // Assumed half-open, not measured homing.
// After host mode selection and explicit REARM, initialise to HOME once.
constexpr bool HOME_ON_STARTUP = false;
constexpr uint32_t COMMAND_MS = 1000;
// Calibrate raw ADC contact threshold on the mounted jaw; no kg/N conversion.
constexpr bool FORCE_CONTACT_ENABLED = false;
constexpr uint16_t CONTACT_THRESHOLD_ADC = 0; // Unset: cannot enable detector.
constexpr uint32_t CONTACT_IGNORE_MS = 200; // Ignore initial mechanical settling.
constexpr uint32_t CONTACT_SUSTAIN_MS = 150; // Consecutive healthy high readings.
constexpr uint32_t SAMPLE_MS = 50;
// Required for host watchdog and bench acquisition.
constexpr bool TELEMETRY_ENABLED = true;
constexpr uint32_t TELEMETRY_MS = 100;
constexpr uint32_t DISCONNECT_MS = 250; // USB host gone this long = disconnect (Serial blips false on open)
}
