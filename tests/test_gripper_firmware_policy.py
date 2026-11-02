"""Compile and exercise hardware-independent MCU policy; not a Teensy build."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class FirmwarePolicy(unittest.TestCase):
    def test_limits_faults_and_rollover(self):
        source = r'''
#include <cassert>
#include "control_policy.h"
#include "gripper_config.h"
int main() {
  assert(!limitsValid(config::ACTUATION_ENABLED, config::SHUNT_VERIFIED,
    config::SHUNT_OHMS, config::MIN_PULSE_US, config::MAX_PULSE_US,
    config::MAX_CURRENT_A, config::MIN_BUS_V, config::MAX_BUS_V, config::COMMAND_MS));
  assert(limitsValid(true,true,0.1,1000,2000,1.0,4.8,6.0,1000));
  assert(!limitsValid(true,false,0.1,1000,2000,1.0,4.8,6.0,1000));
  assert(!limitsValid(true,true,0,1000,2000,1.0,4.8,6.0,1000));
  assert(!limitsValid(true,true,0.1,2000,1000,1.0,4.8,6.0,1000));
  assert(!limitsValid(true,true,0.1,1000,2000,0,4.8,6.0,1000));
  assert(!limitsValid(true,true,0.1,1000,2000,1.0,4.8,27,1000));
  assert(!limitsValid(true,true,0.1,1000,2000,1.0,4.8,6.0,3000));
  assert(electricalHealthy(true,0.5,5.0,1.0,4.8,6.0));
  assert(!electricalHealthy(true,1.0,5.0,1.0,4.8,6.0));
  assert(!electricalHealthy(true,-1.0,5.0,1.0,4.8,6.0));
  assert(!electricalHealthy(false,0.0,5.0,1.0,4.8,6.0));
  assert(!electricalHealthy(true,NAN,5.0,1.0,4.8,6.0));
  assert(!electricalHealthy(true,0.1,4.0,1.0,4.8,6.0));
  assert(!electricalHealthy(true,0.1,7.0,1.0,4.8,6.0));
  // Open-loop bypasses only electrical configuration/readiness.
  assert(commandConfigValid(true,false,false,0,1000,2000,0,0,0,1000));
  assert(!commandConfigValid(false,false,false,0,1000,2000,0,0,0,1000));
  assert(!commandConfigValid(true,false,false,0,0,0,0,0,0,1000));
  assert(!commandConfigValid(true,false,false,0,1000,2000,0,0,0,3000));
  assert(!commandConfigValid(true,true,false,0.1,1000,2000,1,4.8,6,1000));
  assert(commandConfigValid(true,true,true,0.1,1000,2000,1,4.8,6,1000));
  assert(sensorReady(false,false,true));
  assert(!sensorReady(true,false,false));
  assert(!sensorReady(true,true,true));
  assert(sensorReady(true,true,false));
  assert(anglesValid(0,180,20,160,90));
  assert(anglesValid(0,270,20,160,90));
  assert(!anglesValid(0,180,100,160,90));
  assert(!anglesValid(0,180,160,20,90));
  assert(!anglesValid(0,180,20,160,NAN));
  assert(angleAllowed(20,20,160));
  assert(angleAllowed(160,20,160));
  assert(!angleAllowed(19,20,160));
  assert(!angleAllowed(161,20,160));
  assert(!angleAllowed(NAN,20,160));
  assert(!angleAllowed(INFINITY,20,160));
  assert(anglePulse(90,0,180,1000,2000) == 1500);
  assert(anglePulse(90,0,270,1000,2000) == 1333);
  assert(anglePulse(20,0,180,1000,2000) == 1111);
  SensorModeState mode;
  assert(!mode.selected && !mode.armed);
  assert(!mode.rearm(false,true,true));
  assert(mode.select(false,false));
  assert(mode.selected && !mode.enabled && !mode.armed);
  assert(mode.rearm(false,true,true));
  assert(mode.armed);
  assert(!mode.select(true,true)); // Active switch rejected without mutation.
  assert(!mode.enabled && mode.armed);
  assert(mode.select(true,false));
  assert(mode.enabled && !mode.armed);
  assert(!mode.rearm(false,true,false)); // Missing sensor cannot rearm.
  assert(mode.enabled); // No silent fallback.
  assert(mode.select(false,false));
  assert(!mode.armed && !mode.enabled);
  assert(mode.rearm(false,true,true));
  mode.disconnect();
  assert(!mode.selected && !mode.armed);
  assert(!mode.rearm(false,true,true));
  assert(!contactConfigValid(false,true,0.6,1.5,200,150,50,1000));
  assert(!contactConfigValid(true,false,0.6,1.5,200,150,50,1000));
  assert(!contactConfigValid(true,true,0,1.5,200,150,50,1000));
  assert(!contactConfigValid(true,true,1.5,1.5,200,150,50,1000));
  assert(!contactConfigValid(true,true,0.6,1.5,200,50,50,1000));
  assert(!contactConfigValid(true,true,0.6,1.5,200,150,50,400));
  assert(contactConfigValid(true,true,0.6,1.5,200,150,50,1000));
  CurrentContactDetector detector;
  auto sample = [&](uint32_t now, float current, bool healthy = true) {
    return detector.update(now,0,healthy,current,0.6,200,150,100);
  };
  // Startup surge is ignored, and the sustain clock starts after blanking.
  assert(!sample(50,1.0)); assert(!sample(100,1.0));
  assert(!sample(150,1.0)); assert(!sample(200,0.7));
  assert(!sample(250,0.7)); assert(!sample(300,0.7));
  assert(sample(350,0.7));
  // Normal free-closing load never triggers contact.
  detector.reset();
  for (uint32_t now=0; now<1000; now+=50) assert(!sample(now,0.2));
  // A brief spike or dip resets the continuous dwell.
  assert(!sample(1000,0.7)); assert(!sample(1050,0.2));
  assert(!sample(1100,0.7)); assert(!sample(1150,0.7));
  assert(!sample(1200,0.7)); assert(sample(1250,0.7));
  // Invalid, missing or overcurrent-faulted readings cannot bridge the dwell.
  detector.reset();
  assert(!sample(200,0.7)); assert(!sample(250,NAN));
  assert(!sample(300,0.7)); assert(!sample(350,2.0,false));
  assert(!sample(400,0.7)); assert(!sample(550,0.7));
  assert(!sample(600,0.7)); assert(!sample(650,0.7));
  assert(sample(700,0.7));
  // Signed shunt wiring and millis rollover use absolute current/unsigned time.
  detector.reset();
  const uint32_t start = 0xFFFFFF00;
  for (uint32_t offset=200; offset<350; offset+=50)
    assert(!detector.update(start+offset,start,true,-0.7,0.6,200,150,100));
  assert(detector.update(start+350,start,true,-0.7,0.6,200,150,100));
  assert(elapsed(0x20,0xFFFFFFF0,40));
  assert(!elapsed(0x20,0xFFFFFFF0,60));
}
'''
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'policy.cpp'; path.write_text(source)
            binary = Path(folder) / 'policy'
            subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-I', str(ROOT/'firmware/teensy_gripper'), str(path), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
