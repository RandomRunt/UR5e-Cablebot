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
// Fill from the exact servo model, unloaded mechanism trials and PSU ratings.
// No servo pulses are sent until the configuration is explicitly enabled.
constexpr bool ACTUATION_ENABLED = false;
constexpr uint16_t MIN_PULSE_US = 0;
constexpr uint16_t MAX_PULSE_US = 0;
constexpr uint16_t OPEN_PULSE_US = 0;
constexpr uint16_t CLOSE_PULSE_US = 0;
constexpr uint16_t HOME_PULSE_US = 0;  // Commanded reference, NOT sensor homing.
constexpr uint32_t COMMAND_MS = 1000;
constexpr float MAX_CURRENT_A = 0.0f;
constexpr float MIN_BUS_V = 0.0f;
constexpr float MAX_BUS_V = 0.0f;
constexpr uint32_t SAMPLE_MS = 50;
constexpr uint32_t TELEMETRY_MS = 100;
}
