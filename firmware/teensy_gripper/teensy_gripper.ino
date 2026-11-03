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
bool startupHomePending = config::HOME_ON_STARTUP;
SensorModeState sensorMode;
uint32_t activeId = 0, started = 0, sampled = 0, transmitted = 0;
uint16_t commandedPulse = 0;
CurrentContactDetector contactDetector;
bool contactMonitoring = false, contactChecked = false, currentContact = false;
uint32_t contactCommandId = 0;
void clearContact() {
  contactMonitoring = contactChecked = currentContact = false;
  contactCommandId = 0; contactDetector.reset();
}
float busV = NAN, shuntMv = NAN, currentA = NAN, powerW = NAN;
const char *statusDetail = "Starting; actuation disabled until configured";

void reply(uint32_t id, bool ok, const char *reason, bool completed = false,
           bool checked = false, bool detected = false) {
  JsonDocument out;
  out["id"] = id; out["ok"] = ok; out["completed"] = completed;
  out["sensor_mode_selected"] = sensorMode.selected;
  out["ina219_enabled"] = sensorMode.selected && sensorMode.enabled;
  out["contact_checked"] = checked;
  out["current_contact_detected"] = detected;
  out[ok ? "reason" : "error"] = reason;
  serializeJson(out, Serial); Serial.println();
}
void stopSignal() {
  servo.detach(); pinMode(config::SERVO_PIN, OUTPUT); digitalWrite(config::SERVO_PIN, LOW);
}
void trip(const char *reason) {
  stopSignal(); clearContact(); fault = true; statusDetail = reason;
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
  return sensorMode.selected && anglesValid(config::SERVO_MIN_ANGLE_DEG, config::SERVO_MAX_ANGLE_DEG,
    config::MIN_GRIPPER_ANGLE_DEG, config::MAX_GRIPPER_ANGLE_DEG,
    config::HOME_ANGLE_DEG) &&
    commandConfigValid(config::ACTUATION_ENABLED, sensorMode.enabled, config::SHUNT_VERIFIED, config::SHUNT_OHMS,
    config::MIN_PULSE_US, config::MAX_PULSE_US, config::MAX_CURRENT_A,
    config::MIN_BUS_V, config::MAX_BUS_V, config::COMMAND_MS);
}
bool healthy() {
  return electricalHealthy(valid, currentA, busV, config::MAX_CURRENT_A,
                            config::MIN_BUS_V, config::MAX_BUS_V);
}
bool ready() {
  return sensorReady(sensorMode.enabled, healthy(), elapsed(millis(), sampled, 150));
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
  // Protection wins over contact detection. Never interpret overcurrent as grip.
  if (active && contactMonitoring && !fault &&
      !elapsed(millis(), started, config::COMMAND_MS) &&
      contactDetector.update(millis(), started, healthy() && config::SHUNT_VERIFIED,
        currentA, config::CONTACT_CURRENT_A, config::CONTACT_IGNORE_MS,
        config::CONTACT_SUSTAIN_MS, 2 * config::SAMPLE_MS)) {
    stopSignal(); active = false; contactMonitoring = false;
    contactChecked = true; currentContact = true;
    statusDetail = "Sustained current contact detected; cable/jam/end stop unresolved; PWM detached";
    reply(activeId, true, statusDetail, true, true, true);
  }
}
void telemetry() {
  JsonDocument out;
  out["event"] = "telemetry"; out["mcu_time_ms"] = millis();
  out["sensor_mode_selected"] = sensorMode.selected;
  out["ina219_enabled"] = sensorMode.selected && sensorMode.enabled;
  out["shunt_verified"] = sensorMode.selected && sensorMode.enabled && config::SHUNT_VERIFIED; out["valid"] = valid; out["actuator_enabled"] = active; out["fault"] = fault;
  out["bus_voltage_v"] = busV; out["shunt_voltage_mv"] = shuntMv;
  out["current_a"] = currentA; out["power_w"] = powerW;
  out["commanded_pulse_us"] = commandedPulse;
  out["contact_checked"] = contactChecked;
  out["current_contact_detected"] = currentContact;
  out["contact_command_id"] = contactCommandId;
  if (!sensorMode.selected) out["detail"] = "Awaiting SET_SENSOR_MODE; motion disabled";
  else if (!sensorMode.enabled)
    out["detail"] = String("OPEN LOOP: INA219 disabled; electrical/grip feedback unavailable; ") + statusDetail;
  else out["detail"] = !config::SHUNT_VERIFIED && !fault ? "Provisional shunt scaling; verify resistor" : statusDetail;
  serializeJson(out, Serial); Serial.println();
}
void startServo(float angle, uint32_t id) {
  clearContact();
  const uint16_t pulse = anglePulse(angle, config::SERVO_MIN_ANGLE_DEG,
    config::SERVO_MAX_ANGLE_DEG, config::MIN_PULSE_US, config::MAX_PULSE_US);
  commandedPulse = pulse;
  // Teensy Servo.attach() resets to its default pulse. Keep timer interrupts
  // masked until the configured pulse is written, avoiding a default-pulse twitch.
  noInterrupts();
  servo.attach(config::SERVO_PIN, config::MIN_PULSE_US, config::MAX_PULSE_US);
  servo.writeMicroseconds(pulse);
  interrupts();
  active = true; activeId = id; started = millis(); statusDetail = "Servo command active";
}
void command(JsonDocument &in) {
  if (!in["id"].is<uint32_t>() || !in["cmd"].is<const char *>()) { trip("Malformed command"); return; }
  const uint32_t id = in["id"].as<uint32_t>();
  const char *cmd = in["cmd"];
  if (!strcmp(cmd, "STOP")) {
    startupHomePending = false;
    stopSignal(); clearContact(); fault = true; statusDetail = "STOP latched; REARM required";
    if (active) { active = false; reply(activeId, false, "Stopped"); }
    reply(id, true, "Servo signal detached; external power remains on", true); return;
  }
  if (!strcmp(cmd, "SET_SENSOR_MODE")) {
    if (active) { reply(id, false, "Busy; STOP before changing sensor mode"); return; }
    if (!in["use_ina219"].is<bool>()) {
      reply(id, false, "SET_SENSOR_MODE requires boolean use_ina219"); return;
    }
    stopSignal(); clearContact(); sensorMode.armed = false;
    sensorMode.select(in["use_ina219"].as<bool>(), active);
    valid = false; busV = shuntMv = currentA = powerW = NAN;
    if (sensorMode.enabled) {
      Wire.setSDA(config::SDA_PIN); Wire.setSCL(config::SCL_PIN); Wire.begin(); Wire.setClock(100000);
      // 32V ADC range, +/-320mV shunt, 12-bit ADCs, continuous shunt+bus.
      if (!writeRegister(0, 0x399F)) {
        trip("INA219 configuration failed; selected sensor is required");
        reply(id, false, statusDetail); return;
      }
      sampled = millis(); // Allow a conversion before the first scheduled read.
    }
    statusDetail = "Sensor mode selected; inspect and REARM before motion";
    reply(id, true, statusDetail, true); return;
  }
  if (!strcmp(cmd, "REARM")) {
    if (!sensorMode.rearm(active, configured(), ready())) { reply(id, false, "Configuration/sensor/limits not ready"); return; }
    clearContact(); fault = false; statusDetail = "Rearmed"; reply(id, true, statusDetail, true); return;
  }
  if (!strcmp(cmd, "MOVE")) {
    reply(id, false, "Width/grip feedback unavailable; use OPEN/CLOSE/HOME for bench commands"); return;
  }
  float angle = config::HOME_ANGLE_DEG;
  if (!strcmp(cmd, "OPEN") || !strcmp(cmd, "CLOSE")) {
    if (!in["angle_deg"].is<float>() || in["angle_deg"].is<bool>()) {
      reply(id, false, "OPEN/CLOSE require numeric angle_deg"); return;
    }
    angle = in["angle_deg"].as<float>();
  } else if (!strcmp(cmd, "HOME")) {
    if (!in["angle_deg"].isNull()) {
      reply(id, false, "HOME is fixed at 90 degrees; omit angle_deg"); return;
    }
  } else { reply(id, false, "Unknown command"); return; }
  if (!angleAllowed(angle, config::MIN_GRIPPER_ANGLE_DEG, config::MAX_GRIPPER_ANGLE_DEG)) {
    reply(id, false, "angle_deg outside configured gripper limits"); return;
  }
  if (active) { reply(id, false, "Busy"); return; }
  if (!configured()) {
    reply(id, false, "Configure servo pulses/angles and enabled sensor limits first"); return;
  }
  if (fault || !sensorMode.armed || !ready()) {
    reply(id, false, "Fault/unarmed/stale sensor; inspect hardware and REARM"); return;
  }
  const bool closing = !strcmp(cmd, "CLOSE");
  if (!in["require_contact"].isNull() && !in["require_contact"].is<bool>()) {
    reply(id, false, "require_contact must be boolean"); return;
  }
  const bool requireContact = in["require_contact"] | false;
  if (requireContact && (!closing || !sensorMode.enabled || !config::CURRENT_CONTACT_ENABLED)) {
    reply(id, false, "Current contact requested but CLOSE detector is disabled"); return;
  }
  if (closing && sensorMode.enabled && config::CURRENT_CONTACT_ENABLED &&
      !contactConfigValid(sensorMode.enabled, config::SHUNT_VERIFIED,
        config::CONTACT_CURRENT_A, config::MAX_CURRENT_A, config::CONTACT_IGNORE_MS,
        config::CONTACT_SUSTAIN_MS, config::SAMPLE_MS, config::COMMAND_MS)) {
    reply(id, false, "Configure valid current contact threshold/timing with INA219 enabled"); return;
  }
  startupHomePending = false;
  startServo(angle, id);
  contactMonitoring = closing && sensorMode.enabled && config::CURRENT_CONTACT_ENABLED;
  if (contactMonitoring) contactCommandId = id;
}

void setup() {
  stopSignal(); Serial.begin(115200); line.reserve(256);
}
void loop() {
  // Disconnect must win over a same-iteration contact completion.
  if (!Serial) {
    if (active) trip("USB host disconnected");
    sensorMode.disconnect(); valid = false;
    busV = shuntMv = currentA = powerW = NAN; clearContact();
  }
  if (sensorMode.selected && sensorMode.enabled && elapsed(millis(), sampled, config::SAMPLE_MS)) { sampled = millis(); sample(); }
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
  // Serial input (especially STOP) takes priority over one-time startup homing.
  if (startupHomePending && Serial && sensorMode.armed && !active && !fault && configured() && ready()) {
    startupHomePending = false;
    startServo(config::HOME_ANGLE_DEG, 0); // Unsolicited ID 0 completion, never a host transaction.
  }
  if (active && elapsed(millis(), started, config::COMMAND_MS)) {
    stopSignal(); active = false;
    if (contactMonitoring) {
      contactMonitoring = false; contactChecked = true; currentContact = false;
      statusDetail = "CLOSE timed out without sustained current contact; PWM detached";
      reply(activeId, false, statusDetail, true, true, false);
    } else {
      statusDetail = "Command window complete; jaw position/grip unmeasured";
      reply(activeId, true, statusDetail, true);
    }
  }
  if (config::TELEMETRY_ENABLED && Serial && elapsed(millis(), transmitted, config::TELEMETRY_MS)) {
    transmitted = millis(); telemetry();
  }
}
