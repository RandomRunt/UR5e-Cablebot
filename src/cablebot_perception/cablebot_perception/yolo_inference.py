"""Bounded, lazy YOLO subprocess transport; importing this module needs no Torch."""
import json
import math
import os
from pathlib import Path
import select
import struct
import subprocess
import tempfile
import time

import cv2

from .yolo_worker import CLASSES


def validated_detections(items, width, height, confidence):
    """Reject malformed worker output instead of publishing invented observations."""
    if not isinstance(items, list):
        raise RuntimeError('Invalid YOLO detection list')
    result = []
    for item in items:
        if not isinstance(item, dict) or item.get('name') not in CLASSES:
            raise RuntimeError('Unexpected YOLO class')
        score, bounds = item.get('confidence'), item.get('bbox')
        if (type(score) not in (float, int) or not math.isfinite(score) or not 0 <= score <= 1
                or not isinstance(bounds, list) or len(bounds) != 4
                or any(type(v) not in (float, int) or not math.isfinite(v) for v in bounds)):
            raise RuntimeError('Invalid YOLO box/confidence')
        x0, y0, x1, y1 = bounds
        if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
            raise RuntimeError('YOLO box outside input image')
        if score >= confidence:
            result.append(dict(name=item['name'], confidence=float(score), bbox=tuple(bounds), accepted=False))
    return result


class YoloDetector:
    def __init__(self, model, python='/usr/bin/python3', confidence=0.5, image_size=640,
                 threads=2, timeout=2.0, startup_timeout=30.0, worker=None):
        if not math.isfinite(confidence) or not 0 < confidence <= 1:
            raise ValueError('yolo_confidence must be in (0, 1]')
        if (image_size < 32 or image_size % 32 or threads < 1
                or any(not math.isfinite(v) or v <= 0 for v in (timeout, startup_timeout))):
            raise ValueError('Invalid YOLO image size, threads or timeout')
        self.confidence, self.timeout = confidence, timeout
        self.process = None
        self.buffer = b''
        self.failed = None
        self.folder = tempfile.TemporaryDirectory(prefix='cablebot-yolo-')
        self.log = tempfile.TemporaryFile(mode='w+')
        environment = os.environ.copy()
        # Only the isolated worker can see its own user-site/venv dependencies.
        # ROS continues with PYTHONNOUSERSITE=1 and the system NumPy/cv_bridge.
        for key in ('PYTHONPATH', 'PYTHONHOME', 'PYTHONNOUSERSITE', 'LD_LIBRARY_PATH'):
            environment.pop(key, None)
        environment.update(YOLO_CONFIG_DIR=self.folder.name, MPLCONFIGDIR=self.folder.name,
                           CUDA_VISIBLE_DEVICES='-1', OMP_NUM_THREADS=str(threads))
        args = [python, str(worker or Path(__file__).with_name('yolo_worker.py')),
                '--model', str(Path(model).resolve()), '--confidence', str(confidence),
                '--image-size', str(image_size), '--threads', str(threads)]
        try:
            self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=self.log, env=environment, cwd=self.folder.name)
            os.set_blocking(self.process.stdin.fileno(), False)
            reply = self._reply(startup_timeout)
            if reply.get('ready') is not True or set(reply.get('names', {}).values()) != CLASSES:
                raise RuntimeError('YOLO worker did not initialise the Cablebot model')
        except Exception:
            self.close()
            raise

    def _reply(self, timeout):
        end = time.monotonic() + timeout
        while b'\n' not in self.buffer:
            remaining = end - time.monotonic()
            if remaining <= 0 or not select.select([self.process.stdout], [], [], remaining)[0]:
                raise RuntimeError('YOLO worker response timeout')
            chunk = os.read(self.process.stdout.fileno(), 65536)
            if not chunk:
                raise RuntimeError('YOLO worker exited; check the worker Python dependencies')
            self.buffer += chunk
            if len(self.buffer) > 1024 * 1024:
                raise RuntimeError('YOLO worker response too large')
        line, self.buffer = self.buffer.split(b'\n', 1)
        reply = json.loads(line)
        if not isinstance(reply, dict) or 'error' in reply:
            raise RuntimeError('YOLO worker failed: ' + str(reply))
        return reply

    def predict(self, image):
        if self.failed:
            raise RuntimeError(self.failed)
        try:
            ok, encoded = cv2.imencode('.png', image)
            if not ok:
                raise RuntimeError('Could not encode YOLO input')
            payload = encoded.tobytes()
            data = memoryview(struct.pack('!I', len(payload)) + payload)
            end = time.monotonic() + self.timeout
            while data:
                remaining = end - time.monotonic()
                if remaining <= 0 or not select.select([], [self.process.stdin], [], remaining)[1]:
                    raise RuntimeError('YOLO worker input timeout')
                try:
                    count = os.write(self.process.stdin.fileno(), data)
                except BlockingIOError:
                    continue
                if count <= 0:
                    raise RuntimeError('YOLO worker input closed')
                data = data[count:]
            reply = self._reply(max(0.0, end - time.monotonic()))
            return validated_detections(reply.get('detections'), image.shape[1], image.shape[0], self.confidence)
        except Exception as ex:
            self.failed = str(ex)
            self.close()
            raise RuntimeError(self.failed) from ex

    def close(self):
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=2)
            self.process.stdin.close()
            self.process.stdout.close()
            self.process = None
        self.log.close()
        self.folder.cleanup()
