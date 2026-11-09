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
  assert(commandConfigValid(true,500,2500,1000));
  assert(!commandConfigValid(false,500,2500,1000));
  assert(!commandConfigValid(true,499,2500,1000));
  assert(!commandConfigValid(true,500,2501,1000));
  assert(!commandConfigValid(true,2000,1000,1000));
  assert(!commandConfigValid(true,500,2500,3000));
  assert(config::FSR_PIN == 14 && config::ADC_MAX == 4095);
  assert(!config::ACTUATION_ENABLED && !config::FORCE_CONTACT_ENABLED);
  assert(config::CONTACT_THRESHOLD_ADC == 0); // No invented deployment calibration.
  assert(!config::HOME_ON_STARTUP && config::TELEMETRY_ENABLED);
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
  assert(!contactConfigValid(false,600,200,150,50,1000));
  assert(!contactConfigValid(true,0,200,150,50,1000));
  assert(!contactConfigValid(true,4095,200,150,50,1000));
  assert(!contactConfigValid(true,600,200,50,50,1000));
  assert(!contactConfigValid(true,600,200,150,50,400));
  assert(contactConfigValid(true,600,200,150,50,1000));
  ForceContactDetector detector;
  auto sample = [&](uint32_t now, float reading, bool healthy = true) {
    return detector.update(now,0,healthy,reading,600,200,150,100);
  };
  // Initial settling is ignored, and the sustain clock starts after blanking.
  assert(!sample(50,1000)); assert(!sample(100,1000));
  assert(!sample(150,1000)); assert(!sample(200,700));
  assert(!sample(250,700)); assert(!sample(300,700));
  assert(sample(350,700));
  // Normal free-closing load never triggers contact.
  detector.reset();
  for (uint32_t now=0; now<1000; now+=50) assert(!sample(now,200));
  // A brief spike or dip resets the continuous dwell.
  assert(!sample(1000,700)); assert(!sample(1050,200));
  assert(!sample(1100,700)); assert(!sample(1150,700));
  assert(!sample(1200,700)); assert(sample(1250,700));
  // Invalid, missing or faulted readings cannot bridge the dwell.
  detector.reset();
  assert(!sample(200,700)); assert(!sample(250,NAN));
  assert(!sample(300,700)); assert(!sample(350,4095,false));
  assert(!sample(400,700)); assert(!sample(550,700));
  assert(!sample(600,700)); assert(!sample(650,700));
  assert(sample(700,700));
  // Millis rollover uses unsigned time.
  detector.reset();
  const uint32_t start = 0xFFFFFF00;
  for (uint32_t offset=200; offset<350; offset+=50)
    assert(!detector.update(start+offset,start,true,700,600,200,150,100));
  assert(detector.update(start+350,start,true,700,600,200,150,100));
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
