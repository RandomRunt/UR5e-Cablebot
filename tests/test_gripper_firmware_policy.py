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
