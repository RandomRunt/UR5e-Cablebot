// Teensy 4.1, USB Type: Serial. Libraries: ArduinoJson 7, Servo, Wire.
// OPEN/CLOSE/HOME are bounded servo command windows, not measured jaw/grip results.
#include <ArduinoJson.h>
#include <Servo.h>
#include <Wire.h>
#include "gripper_config.h"
#include "control_policy.h"

Servo servo;
String line;
bool discardLine = false, active = false, fault = false, valid = false;
uint32_t activeId = 0, started = 0, sampled = 0, transmitted = 0;
uint16_t commandedPulse = 0;
float busV = NAN, shuntMv = NAN, currentA = NAN, powerW = NAN;
const char *detail = "Starting; actuation disabled until configured";

void reply(uint32_t id, bool ok, const char *reason, bool completed = false) {
  JsonDocument out;
  out["id"] = id; out["ok"] = ok; out["completed"] = completed;
  out[ok ? "reason" : "error"] = reason;
  serializeJson(out, Serial); Serial.println();
}
void stopSignal() {
  servo.detach(); pinMode(config::SERVO_PIN, OUTPUT); digitalWrite(config::SERVO_PIN, LOW);
}
void trip(const char *reason) {
  stopSignal(); fault = true; detail = reason;
  if (active) { active = false; reply(activeId, false, reason); }
}
bool writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(config::INA_ADDRESS); Wire.write(reg);
  Wire.write(uint8_t(value >> 8)); Wire.write(uint8_t(value));
  return Wire.endTransmission() == 0;
}
bool readRegister(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(config::INA_ADDRESS); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(config::INA_ADDRESS, uint8_t(2)) != 2) return false;
  value = (uint16_t(Wire.read()) << 8) | uint16_t(Wire.read()); return true;
}
bool configured() {
  return limitsValid(config::ACTUATION_ENABLED, config::SHUNT_VERIFIED, config::SHUNT_OHMS,
    config::MIN_PULSE_US, config::MAX_PULSE_US, config::MAX_CURRENT_A,
    config::MIN_BUS_V, config::MAX_BUS_V, config::COMMAND_MS);
}
bool healthy() {
  return electricalHealthy(valid, currentA, busV, config::MAX_CURRENT_A,
                            config::MIN_BUS_V, config::MAX_BUS_V);
}
void sample() {
  uint16_t bus = 0, shunt = 0;
  valid = readRegister(2, bus) && readRegister(1, shunt);
  // 32V ADC range, but INA219 physical common-mode rating is 26V maximum.
  // Shunt register is signed, 10 uV/LSB. Detect near full-scale +/-320 mV.
  valid = valid && (bus & 2) && !(bus & 1) && abs(int(int16_t(shunt))) < 31900 &&
          isfinite(config::SHUNT_OHMS) && config::SHUNT_OHMS > 0;
  if (valid) {
    busV = (bus >> 3) * 0.004f; shuntMv = int16_t(shunt) * 0.01f;
    currentA = shuntMv / (1000.0f * config::SHUNT_OHMS);
    powerW = busV * currentA;  // Load-side (VIN-) power, signed.
    if (busV > 26.0f) valid = false;
  }
  if (!valid) { busV = shuntMv = currentA = powerW = NAN; trip("INA219 read/range fault"); }
  else if (configured() && !healthy()) trip("Current/voltage limit exceeded");
}
void telemetry() {
  JsonDocument out;
  out["event"] = "telemetry"; out["mcu_time_ms"] = millis();
  out["shunt_verified"] = config::SHUNT_VERIFIED; out["valid"] = valid; out["actuator_enabled"] = active; out["fault"] = fault;
  out["bus_voltage_v"] = busV; out["shunt_voltage_mv"] = shuntMv;
  out["current_a"] = currentA; out["power_w"] = powerW;
  out["commanded_pulse_us"] = commandedPulse;
  out["detail"] = !config::SHUNT_VERIFIED && !fault ? "Provisional shunt scaling; verify resistor" : detail;
  serializeJson(out, Serial); Serial.println();
}
void command(JsonDocument &in) {
  if (!in["id"].is<uint32_t>() || !in["cmd"].is<const char *>()) { trip("Malformed command"); return; }
  const uint32_t id = in["id"].as<uint32_t>();
  const char *cmd = in["cmd"];
  if (!strcmp(cmd, "STOP")) {
    stopSignal(); fault = true; detail = "STOP latched; REARM required";
    if (active) { active = false; reply(activeId, false, "Stopped"); }
    reply(id, true, "Servo signal detached; external power remains on", true); return;
  }
  if (!strcmp(cmd, "REARM")) {
    if (active || !configured() || !healthy() || elapsed(millis(), sampled, 150)) { reply(id, false, "Configuration/sensor/limits not ready"); return; }
    fault = false; detail = "Rearmed"; reply(id, true, detail, true); return;
  }
  if (!strcmp(cmd, "MOVE")) {
    reply(id, false, "Width/grip feedback unavailable; use OPEN/CLOSE/HOME for bench commands"); return;
  }
  uint16_t pulse = 0;
  if (!strcmp(cmd, "OPEN")) pulse = config::OPEN_PULSE_US;
  else if (!strcmp(cmd, "CLOSE")) pulse = config::CLOSE_PULSE_US;
  else if (!strcmp(cmd, "HOME")) pulse = config::HOME_PULSE_US;
  else { reply(id, false, "Unknown command"); return; }
  if (active) { reply(id, false, "Busy"); return; }
  if (!configured() || pulse < config::MIN_PULSE_US || pulse > config::MAX_PULSE_US) {
    reply(id, false, "Configure verified servo pulses, shunt and electrical limits first"); return;
  }
  if (fault || !healthy() || elapsed(millis(), sampled, 150)) {
    reply(id, false, "Fault/stale sensor; inspect hardware and REARM"); return;
  }
  commandedPulse = pulse;
  // Teensy Servo.attach() resets to its default pulse. Keep timer interrupts
  // masked until the configured pulse is written, avoiding a default-pulse twitch.
  noInterrupts();
  servo.attach(config::SERVO_PIN, config::MIN_PULSE_US, config::MAX_PULSE_US);
  servo.writeMicroseconds(pulse);
  interrupts();
  active = true; activeId = id; started = millis(); detail = "Servo command active";
}
void setup() {
  stopSignal(); Serial.begin(115200); line.reserve(256);
  Wire.setSDA(config::SDA_PIN); Wire.setSCL(config::SCL_PIN); Wire.begin(); Wire.setClock(100000);
  // Datasheet: 32V ADC range, +/-320mV shunt, 12-bit ADCs, continuous shunt+bus.
  if (!writeRegister(0, 0x399F)) trip("INA219 configuration failed");
}
void loop() {
  if (!Serial && active) trip("USB host disconnected");
  // Bound serial work so an input flood cannot starve sensor/timeout checks.
  for (unsigned n = 0; n < 128 && Serial.available(); ++n) {
    const char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (!discardLine && line.length() < 255) line += c;
      else { discardLine = true; line = ""; trip("Serial line overflow"); }
      continue;
    }
    if (discardLine) { discardLine = false; line = ""; continue; }
    JsonDocument in;
    if (deserializeJson(in, line)) trip("Invalid JSON"); else command(in);
    line = "";
  }
  if (elapsed(millis(), sampled, config::SAMPLE_MS)) { sampled = millis(); sample(); }
  if (active && elapsed(millis(), started, config::COMMAND_MS)) {
    stopSignal(); active = false; detail = "Command window complete; jaw position/grip unmeasured";
    reply(activeId, true, detail, true);
  }
  if (Serial && elapsed(millis(), transmitted, config::TELEMETRY_MS)) {
    transmitted = millis(); telemetry();
  }
}
