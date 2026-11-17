# INA219 calibration retired

The gripper now uses an FSR on A0. Old current CSV/report commands and INA219
cutoff candidates do not apply. Use [the FSR bench guide](teensy_gripper/README.md)
and `firmware/test_gripper.py` for sensor-only, servo-only and combined trials.
`calibrate_gripper.py` now aliases this tool with the same arguments.
