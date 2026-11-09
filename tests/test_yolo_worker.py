"""Isolated worker protocol, actual checkpoint smoke and bounded failures. No ROS.

The real-checkpoint case requires optional worker dependencies in system Python
3.10's user site, or CABLEBOT_YOLO_PYTHON pointing to a compatible Python 3.10 venv.
Blank-image inference is a wiring check, not detection-accuracy validation.
"""
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cablebot_perception'))
from cablebot_perception.yolo_inference import YoloDetector

MODEL = ROOT / 'src/cablebot_perception/models/cablebot_yolo.pt'


class Worker(unittest.TestCase):
    def test_actual_checkpoint_from_isolated_worker(self):
        detector = YoloDetector(MODEL, python=os.environ.get('CABLEBOT_YOLO_PYTHON', '/usr/bin/python3'))
        try:
            for _ in range(2):
                self.assertEqual(detector.predict(np.full((480, 640, 3), 255, np.uint8)), [])
            self.assertIsNotNone(detector.process)
        finally:
            detector.close()
            detector.close()

    def test_inference_timeout_stops_worker_and_latches_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            worker = Path(directory) / 'worker.py'
            worker.write_text('''import json,sys,time
print(json.dumps(dict(ready=True,names={0:'usb_a_connector',1:'rj45_connector',2:'usb_a_port',3:'rj45_port'})),flush=True)
sys.stdin.buffer.read(4)
time.sleep(10)
''')
            detector = YoloDetector(MODEL, timeout=0.15, worker=worker)
            start = time.monotonic()
            with self.assertRaisesRegex(RuntimeError, 'timeout'):
                detector.predict(np.zeros((20, 20, 3), np.uint8))
            self.assertLess(time.monotonic() - start, 3)
            self.assertIsNone(detector.process)
            with self.assertRaisesRegex(RuntimeError, 'timeout'):
                detector.predict(np.zeros((20, 20, 3), np.uint8))
            detector.close()

    def test_startup_error_is_explicit(self):
        with tempfile.TemporaryDirectory() as directory:
            worker = Path(directory) / 'worker.py'
            worker.write_text('print(\'{"error":"injected missing dependency"}\',flush=True)\n')
            with self.assertRaisesRegex(RuntimeError, 'missing dependency'):
                YoloDetector(MODEL, worker=worker)


if __name__ == '__main__':
    unittest.main()
