"""Isolated YOLO26 CPU worker: framed PNG input, one JSON reply per image.

No ROS imports. Keeping Torch/Ultralytics here avoids their NumPy/OpenCV versions
entering Humble's system-Python cv_bridge process. stdout is protocol-only.
"""
import argparse
import contextlib
import json
from pathlib import Path
import struct
import sys


CLASSES = {'usb_a_connector', 'rj45_connector', 'usb_a_port', 'rj45_port'}


def send(value):
    print(json.dumps(value, allow_nan=False), flush=True)


def read_exact(stream, size):
    data = bytearray()
    while len(data) < size:
        chunk = stream.read(size - len(data))
        if not chunk:
            raise EOFError('Image stream closed')
        data.extend(chunk)
    return bytes(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True)
    parser.add_argument('--confidence', type=float, default=0.5)
    parser.add_argument('--image-size', type=int, default=640)
    parser.add_argument('--threads', type=int, default=2)
    args = parser.parse_args()
    try:
        if sys.version_info[:2] != (3, 10):
            raise RuntimeError('YOLO worker requires Python 3.10 for this Humble workspace')
        if not Path(args.model).is_file():
            raise RuntimeError('YOLO weights missing: ' + args.model)
        with contextlib.redirect_stdout(sys.stderr):
            import cv2
            import numpy as np
            import torch
            from ultralytics import YOLO
            model = YOLO(args.model)
            if model.task != 'detect' or set(model.names.values()) != CLASSES:
                raise RuntimeError('Expected the four-class Cablebot detection checkpoint')
            # Initialise the predictor once. Ultralytics changes Torch thread count
            # during setup, so apply the configured bound after this warm-up.
            model.predict(np.zeros((480, 640, 3), np.uint8), device='cpu',
                          imgsz=args.image_size, conf=args.confidence, verbose=False)
            torch.set_num_threads(args.threads)
        send(dict(ready=True, names=model.names))
        stream = sys.stdin.buffer
        while True:
            try:
                size = struct.unpack('!I', read_exact(stream, 4))[0]
            except EOFError:
                break
            if not 0 < size <= 32 * 1024 * 1024:
                raise RuntimeError('Invalid encoded image size')
            payload = read_exact(stream, size)
            with contextlib.redirect_stdout(sys.stderr):
                image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    raise RuntimeError('Invalid PNG image')
                result = model.predict(image, device='cpu', imgsz=args.image_size,
                                       conf=args.confidence, verbose=False)[0]
                boxes = [dict(name=result.names[int(kind)], confidence=float(confidence),
                              bbox=[float(v) for v in bounds])
                         for bounds, kind, confidence in zip(result.boxes.xyxy.tolist(),
                                                             result.boxes.cls.tolist(),
                                                             result.boxes.conf.tolist())]
            send(dict(detections=boxes))
    except Exception as ex:
        send(dict(error=str(ex)))
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
