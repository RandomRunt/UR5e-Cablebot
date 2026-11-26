// Teensy 4.1, USB Type: Serial. Libraries: ArduinoJson 7, Servo.
// OPEN/CLOSE/HOME are bounded servo command windows, not measured jaw/grip results.
// The servo is attached once and then holds its last commanded position (plain Servo
// writes); only STOP, a fault, a sensor-mode change or USB disconnect release it.
#include <ArduinoJson.h>
#include <Servo.h>
#include "gripper_config.h"
#include "control_policy.h"

Servo servo;
String line;
bool discardLine = false, active = false, fault = false, valid = false, attached = false;
bool startupHomePending = config::HOME_ON_STARTUP;
SensorModeState sensorMode;
uint32_t activeId = 0, started = 0, sampled = 0, transmitted = 0;
uint16_t commandedPulse = 0;
ForceContactDetector contactDetector;
bool contactMonitoring = false, contactChecked = false, forceContact = false;
uint32_t contactCommandId = 0;
void clearContact() {
  contactMonitoring = contactChecked = forceContact = false;
  contactCommandId = 0; contactDetector.reset();
}
uint16_t forceRaw = 0;
const char *statusDetail = "Starting; actuation disabled until configured";

void reply(uint32_t id, bool ok, const char *reason, bool completed = false,
           bool checked = false, bool detected = false) {
  JsonDocument out;
  out["id"] = id; out["ok"] = ok; out["completed"] = completed;
  out["sensor_mode_selected"] = sensorMode.selected;
  out["fsr_enabled"] = sensorMode.selected && sensorMode.enabled;
  out["contact_checked"] = checked;
  out["force_contact_detected"] = detected;
  out[ok ? "reason" : "error"] = reason;
  serializeJson(out, Serial); Serial.println();
}
// Releases the servo (no holding torque). Safety paths only, never on normal completion.
void stopSignal() {
  servo.detach(); attached = false; pinMode(config::SERVO_PIN, OUTPUT); digitalWrite(config::SERVO_PIN, LOW);
}
void trip(const char *reason) {
  stopSignal(); clearContact(); fault = true; statusDetail = reason;
  if (active) { active = false; reply(activeId, false, reason); }
}
bool configured() {
  return sensorMode.selected && anglesValid(config::SERVO_MIN_ANGLE_DEG, config::SERVO_MAX_ANGLE_DEG,
    config::MIN_GRIPPER_ANGLE_DEG, config::MAX_GRIPPER_ANGLE_DEG,
    config::HOME_ANGLE_DEG) &&
    commandConfigValid(config::ACTUATION_ENABLED, config::MIN_PULSE_US,
                       config::MAX_PULSE_US, config::COMMAND_MS);
}
bool healthy() { return valid && forceRaw < config::ADC_MAX; }
bool ready() {
  return sensorReady(sensorMode.enabled, healthy(), elapsed(millis(), sampled, 150));
}
void sample() {
  const int reading = analogRead(config::FSR_PIN);
  valid = reading >= 0 && reading < config::ADC_MAX;
  forceRaw = reading < 0 ? 0 : uint16_t(reading);
  // Saturation may indicate excessive pressure or a short to 3.3V. Never grip evidence.
  if (!valid) trip("FSR ADC saturated/out of range");
  if (active && contactMonitoring && !fault &&
      !elapsed(millis(), started, config::COMMAND_MS) &&
      contactDetector.update(millis(), started, healthy(),
        forceRaw, config::CONTACT_THRESHOLD_ADC, config::CONTACT_IGNORE_MS,
        config::CONTACT_SUSTAIN_MS, 2 * config::SAMPLE_MS)) {
    stopSignal(); active = false; contactMonitoring = false;
    contactChecked = true; forceContact = true;
    statusDetail = "Sustained FSR contact detected; retention unverified; PWM detached";
    reply(activeId, true, statusDetail, true, true, true);
  }
}
void telemetry() {
  JsonDocument out;
  out["event"] = "telemetry"; out["mcu_time_ms"] = millis();
  out["sensor_mode_selected"] = sensorMode.selected;
  out["fsr_enabled"] = sensorMode.selected && sensorMode.enabled;
  out["valid"] = valid; out["actuator_enabled"] = active; out["fault"] = fault;
  out["servo_holding"] = attached;
  out["force_raw_adc"] = forceRaw;
  out["force_voltage_v"] = valid ? forceRaw * (3.3f / config::ADC_MAX) : NAN;
  out["commanded_pulse_us"] = commandedPulse;
  out["contact_checked"] = contactChecked;
  out["force_contact_detected"] = forceContact;
  out["contact_command_id"] = contactCommandId;
  if (!sensorMode.selected) out["detail"] = "Awaiting SET_SENSOR_MODE; motion disabled";
  else if (!sensorMode.enabled)
    out["detail"] = String("OPEN LOOP: FSR disabled; contact feedback unavailable; ") + statusDetail;
  else out["detail"] = statusDetail;
  serializeJson(out, Serial); Serial.println();
}
void startServo(float angle, uint32_t id) {
  clearContact();
  const uint16_t pulse = anglePulse(angle, config::SERVO_MIN_ANGLE_DEG,
    config::SERVO_MAX_ANGLE_DEG, config::MIN_PULSE_US, config::MAX_PULSE_US);
  commandedPulse = pulse;
  if (!attached) {
    // First move after REARM: Teensy Servo.attach() starts at its default pulse, so keep
    // interrupts masked until the target is written, avoiding a default-pulse twitch.
    noInterrupts();
    servo.attach(config::SERVO_PIN, config::MIN_PULSE_US, config::MAX_PULSE_US);
    servo.writeMicroseconds(pulse);
    interrupts();
    attached = true;
  } else {
    // Already attached and holding: just change the target, like a plain servo command.
    servo.writeMicroseconds(pulse);
  }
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
    if (!in["use_fsr"].is<bool>()) {
      reply(id, false, "SET_SENSOR_MODE requires boolean use_fsr"); return;
    }
    stopSignal(); clearContact(); sensorMode.armed = false;
    sensorMode.select(in["use_fsr"].as<bool>(), active);
    valid = false; forceRaw = 0;
    if (sensorMode.enabled) {
      sampled = millis(); sample();
      if (!valid) { reply(id, false, statusDetail); return; }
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
    reply(id, false, "Configure servo pulses/angles first"); return;
  }
  if (fault || !sensorMode.armed || !ready()) {
    reply(id, false, "Fault/unarmed/stale sensor; inspect hardware and REARM"); return;
  }
  const bool closing = !strcmp(cmd, "CLOSE");
  if (!in["require_contact"].isNull() && !in["require_contact"].is<bool>()) {
    reply(id, false, "require_contact must be boolean"); return;
  }
  const bool requireContact = in["require_contact"] | false;
  if (requireContact && (!closing || !sensorMode.enabled || !config::FORCE_CONTACT_ENABLED)) {
    reply(id, false, "FSR contact requested but CLOSE detector is disabled"); return;
  }
  if (closing && sensorMode.enabled && config::FORCE_CONTACT_ENABLED &&
      !contactConfigValid(sensorMode.enabled, config::CONTACT_THRESHOLD_ADC, config::CONTACT_IGNORE_MS,
        config::CONTACT_SUSTAIN_MS, config::SAMPLE_MS, config::COMMAND_MS)) {
    reply(id, false, "Configure valid FSR ADC threshold/timing with FSR enabled"); return;
  }
  startupHomePending = false;
  startServo(angle, id);
  contactMonitoring = closing && sensorMode.enabled && config::FORCE_CONTACT_ENABLED;
  if (contactMonitoring) contactCommandId = id;
}

void setup() {
  stopSignal(); pinMode(config::FSR_PIN, INPUT);
  analogReadResolution(12); analogReadAveraging(8);
  Serial.begin(115200); line.reserve(256);
}
void loop() {
  // Disconnect must win over a same-iteration contact completion. Teensy's Serial reads
  // false for about 15 ms after the host opens the port, so only a sustained loss counts;
  // otherwise a command sent right after opening (e.g. SET_SENSOR_MODE) is undone.
  static uint32_t lastConnected = 0;
  if (Serial) lastConnected = millis();
  if (!Serial && elapsed(millis(), lastConnected, config::DISCONNECT_MS)) {
    if (active) trip("USB host disconnected");
    else if (attached) stopSignal();  // no host: stop holding
    sensorMode.disconnect(); valid = false;
    forceRaw = 0; clearContact();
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
  // End of the command window: the servo keeps holding the commanded position.
  if (active && elapsed(millis(), started, config::COMMAND_MS)) {
    active = false;
    if (contactMonitoring) {
      contactMonitoring = false; contactChecked = true; forceContact = false;
      statusDetail = "CLOSE timed out without sustained force contact; holding commanded position";
      reply(activeId, false, statusDetail, true, true, false);
    } else {
      statusDetail = "Command window complete; holding commanded position; jaw position/grip unmeasured";
      reply(activeId, true, statusDetail, true);
    }
  }
  if (config::TELEMETRY_ENABLED && Serial && elapsed(millis(), transmitted, config::TELEMETRY_MS)) {
    transmitted = millis(); telemetry();
  }
}
