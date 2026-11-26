"""Run the actual sketch with native GPIO/USB/servo stubs; no hardware validation."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SketchTest(unittest.TestCase):
    def test_startup_ramp_stop_and_limits(self):
        json_headers = Path.home() / 'Arduino/libraries/ArduinoJson/src'
        if not (json_headers / 'ArduinoJson.h').is_file():
            self.skipTest('ArduinoJson 7 headers not installed in ~/Arduino/libraries')
        stubs = r'''
#pragma once
#include <string>
#include <cstdint>
#include <cmath>
using String = std::string;
constexpr int OUTPUT=1, INPUT=0, LOW=0;
uint32_t clockMs=0;
uint32_t millis() { return clockMs; }
void pinMode(int,int) {} void digitalWrite(int,int) {}
void noInterrupts() {} void interrupts() {}
void analogReadResolution(int) {} void analogReadAveraging(int) {}
int adcReading=100;
int analogRead(int) { return adcReading; }
struct FakeSerial {
  bool connected=false; std::string input, output;
  operator bool() const { return connected; }
  void begin(int) {}
  int available() { return input.size(); }
  char read() { char c=input[0]; input.erase(0,1); return c; }
  size_t write(uint8_t c) { output += char(c); return 1; }
  size_t write(const uint8_t *data,size_t size) { output.append((const char*)data,size); return size; }
  void println() { output+='\n'; }
} Serial;
class Servo {
 public:
  bool attached=false; int pulse=0;
  void attach(int,int,int) { attached=true; }
  void detach() { attached=false; }
  void writeMicroseconds(int value) { pulse=value; }
};
'''
        source = r'''
#include <cassert>
#include "Servo.h"
#include "teensy_gripper.ino"
void tick(uint32_t duration) {
  for (uint32_t n=0;n<duration;n+=20) { clockMs+=20; loop(); }
}
void send(const char* json) { Serial.input=std::string(json)+"\n"; loop(); }
int main() {
  setup();
  assert(!active && !servo.attached && !homed && !trajectory.known);
  tick(1000); // Boot never moves, even with no USB host.
  assert(!active && !servo.attached && !fault && !trajectory.known);
  // USB data can arrive before Teensy's DTR + 15 ms Serial-ready predicate.
  send(R"({"cmd":"SET_SENSOR_MODE","use_fsr":false,"id":100})");
  assert(!sensorMode.selected && !active && !Serial.input.empty());
  Serial.connected=true;
  loop();
  assert(sensorMode.selected && !sensorMode.armed && Serial.input.empty());
  send(R"({"cmd":"SET_SENSOR_MODE","use_fsr":false,"id":1})");
  assert(sensorMode.selected && !sensorMode.enabled && !sensorMode.armed);
  send(R"({"cmd":"SET_ANGLE","angle_deg":80,"id":2})");
  assert(!active); // Explicit rearm remains required after startup.
  send(R"({"cmd":"REARM","id":3})"); assert(sensorMode.armed);
  send(R"({"cmd":"OPEN","angle_deg":100,"id":30})");
  assert(!active && !homed && !trajectory.known);
  send(R"({"cmd":"HOME","id":31})");
  assert(active && !homed && trajectory.commanded==90 && !trajectory.moving);
  send(R"({"cmd":"STOP","id":32})"); tick(1000);
  assert(!active && !homed && fault);
  send(R"({"cmd":"REARM","id":33})"); tick(1000);
  assert(!active && !homed); // REARM never homes implicitly.
  send(R"({"cmd":"HOME","id":34})"); tick(1000);
  assert(homed && !active && trajectory.commanded==90);
  send(R"({"cmd":"STEP_CLOSE","step_deg":5,"speed_deg_s":5,"id":4})");
  assert(active && trajectory.target==85 && trajectory.commanded==90);
  tick(500); assert(trajectory.commanded==87.5f && active);
  send(R"({"cmd":"SET_ANGLE","angle_deg":100,"id":5})");
  assert(trajectory.target==85); // Busy cannot replace an in-flight trajectory.
  send(R"({"cmd":"STOP","id":6})");
  const float stopped=trajectory.commanded;
  tick(1000); assert(fault && !active && !servo.attached && trajectory.commanded==stopped);
  send(R"({"cmd":"STEP_OPEN","id":7})"); assert(!active);
  send(R"({"cmd":"REARM","id":8})");
  send(R"({"cmd":"STEP_OPEN","step_deg":1,"speed_deg_s":5,"id":9})");
  tick(1200); assert(!active && trajectory.commanded==stopped+1);
  send(R"({"cmd":"SET_ANGLE","angle_deg":181,"id":10})"); assert(!active);
  send(R"({"cmd":"SET_ANGLE","angle_deg":0,"speed_deg_s":0,"id":11})"); assert(!active);
  send(R"({"cmd":"STEP_CLOSE","step_deg":-1,"id":12})"); assert(!active);
  send(R"({"cmd":"SET_ANGLE","angle_deg":true,"id":13})"); assert(!active);
  send(R"({"cmd":"SET_ANGLE","angle_deg":0,"speed_deg_s":90,"id":14})");
  tick(2200); assert(!active && trajectory.commanded==0);
  send(R"({"cmd":"STEP_CLOSE","step_deg":1,"id":15})"); assert(!active);
  send(R"({"cmd":"SET_ANGLE","angle_deg":180,"speed_deg_s":90,"id":16})");
  tick(3000); assert(!active && trajectory.commanded==180);
  send(R"({"cmd":"STEP_OPEN","step_deg":1,"id":17})"); assert(!active);
  send(R"({"cmd":"SET_ANGLE","angle_deg":90,"speed_deg_s":5,"id":18})");
  tick(200); Serial.connected=false; loop();
  assert(fault && !active && !servo.attached); // USB loss cancels non-startup motion.
  Serial.connected=true;
  send(R"({"cmd":"SET_SENSOR_MODE","use_fsr":true,"id":19})");
  send(R"({"cmd":"REARM","id":20})");
  adcReading=700;
  send(R"({"cmd":"SET_ANGLE","angle_deg":90,"id":21})");
  tick(500);
  assert(!active && contactChecked && forceContact && trajectory.commanded > 90);
  assert(!servo.attached && !fault); // Contact interrupts a ramp before its target.
  adcReading=100;
  send(R"({"cmd":"OPEN","angle_deg":180,"speed_deg_s":90,"id":22})");
  tick(1200); assert(!active && trajectory.commanded==180 && !forceContact);
  send(R"({"cmd":"CLOSE","angle_deg":179,"speed_deg_s":10,"require_contact":true,"id":23})");
  tick(1200); assert(!active && contactChecked && !forceContact && !fault);
  send(R"({"cmd":"SET_ANGLE","angle_deg":90,"id":24})");
  adcReading=4095; tick(60); assert(fault && !active && !servo.attached);
  telemetry();
  assert(Serial.output.find("\"position_feedback_available\":false")!=std::string::npos);
  assert(Serial.output.find("\"commanded_angle_deg\":")!=std::string::npos);
}
'''
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder / 'Servo.h').write_text(stubs)
            # A second, explicitly synthetic calibrated configuration exercises
            # real sketch contact detection without inventing a deployed threshold.
            (folder / 'teensy_gripper.ino').write_text(
                (ROOT / 'firmware/teensy_gripper/teensy_gripper.ino').read_text())
            config = (ROOT / 'firmware/teensy_gripper/gripper_config.h').read_text()
            config = config.replace('FORCE_CONTACT_ENABLED = false', 'FORCE_CONTACT_ENABLED = true')
            config = config.replace('CONTACT_THRESHOLD_ADC = 0', 'CONTACT_THRESHOLD_ADC = 600')
            (folder / 'gripper_config.h').write_text(config)
            (folder / 'sketch.cpp').write_text(source)
            binary = folder / 'sketch'
            subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-I', str(folder), '-I', str(json_headers),
                            '-I', str(ROOT / 'firmware/teensy_gripper'),
                            str(folder / 'sketch.cpp'), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
