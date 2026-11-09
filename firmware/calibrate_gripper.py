#!/usr/bin/env python3
"""Compatibility entrypoint for the FSR bench tool; old INA219 trials are retired."""
from test_gripper import main

if __name__ == '__main__':
    raise SystemExit(main())
