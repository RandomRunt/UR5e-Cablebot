#pragma once
#include <stdint.h>

namespace config {
constexpr uint8_t SERVO_PIN = 6;
constexpr uint8_t SDA_PIN = 18;
constexpr uint8_t SCL_PIN = 19;
constexpr uint8_t INA_ADDRESS = 0x40;  // Verify address straps.
// Verify the physical shunt (often labelled R100 = 0.1 ohm). This is provisional.
constexpr float SHUNT_OHMS = 0.1f;
constexpr bool SHUNT_VERIFIED = false;
// INA219 mode is selected by ROS SET_SENSOR_MODE after USB connects.
// Boot performs no I2C reads and permits no motion until selection and REARM.
// Fill from the exact servo model, unloaded mechanism trials and PSU ratings.
// No servo pulses are sent until the configuration is explicitly enabled.
constexpr bool ACTUATION_ENABLED = true;
constexpr uint16_t MIN_PULSE_US = 544;  // Servo library default range; confirm
constexpr uint16_t MAX_PULSE_US = 2400;
// Pulse endpoints above correspond to these calibrated servo angles.
// Degrees are command coordinates, never measured angle or jaw position.
constexpr float SERVO_MIN_ANGLE_DEG = 0.0f;
constexpr float SERVO_MAX_ANGLE_DEG = 180.0f;  // Set exact servo travel (e.g. 270).
constexpr float MIN_GRIPPER_ANGLE_DEG = 35.0f;  // Prototype bench range; recheck on rebuilt gripper
constexpr float MAX_GRIPPER_ANGLE_DEG = 150.0f;
constexpr float HOME_ANGLE_DEG = 150.0f; // Start position: assumed closed (0 mm), not measured homing.
// After host mode selection and explicit REARM, initialise to HOME once.
constexpr bool HOME_ON_STARTUP = true;
constexpr uint32_t COMMAND_MS = 1000;
// false: cut the servo signal when a command finishes. true: keep driving the last
// position until the next command, STOP, fault or USB disconnect. A held servo can
// stall against the connector; without INA219 nothing limits its current.
constexpr bool HOLD_SIGNAL_AFTER_COMMAND = false;
constexpr float MAX_CURRENT_A = 0.0f;
constexpr float MIN_BUS_V = 0.0f;
constexpr float MAX_BUS_V = 0.0f;
// Opt-in contact heuristic for CLOSE only. Calibrate before enabling.
// Threshold must exceed free-closing load and remain below MAX_CURRENT_A.
constexpr bool CURRENT_CONTACT_ENABLED = false;
constexpr float CONTACT_CURRENT_A = 0.0f; // No guessed grip threshold.
constexpr uint32_t CONTACT_IGNORE_MS = 200; // Ignore motor startup surge.
constexpr uint32_t CONTACT_SUSTAIN_MS = 150; // Consecutive healthy high readings.
constexpr uint32_t SAMPLE_MS = 50;
constexpr uint32_t TELEMETRY_MS = 100;
}
