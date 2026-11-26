#!/usr/bin/env python3
"""Pick training frames from a Cablebot rosbag (D435 colour topic).

The arm is still in these bags; cables and the box were moved by hand. So a usable frame is
one where the image has settled (almost no pixels change from frame to frame for --hold
seconds), and each settled arrangement is kept once: the sharpest frame of the still stretch,
and only if enough pixels differ from the last kept frame. Change is measured as the fraction
of pixels that changed by more than sensor noise, so a small port moving still counts. Frames with a hand still in view are not detected; check the
contact sheet and delete those.

Run with ROS Humble sourced (rosbag2_py), system Python:
    source /opt/ros/humble/setup.bash
    PYTHONNOUSERSITE=1 /usr/bin/python3 training/yolo/extract_frames.py BAG_DIR OUT_DIR [--still 0.005] [--change 0.01] ...
Writes OUT_DIR/<bag>_NNNN.jpg; frames.csv and contact_sheet.jpg go to the review folder.
"""
import argparse
import csv
import os

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

TOPIC = '/camera/camera/color/image_raw'
NOISE = 12     # grey levels: a pixel change above this is real, below it is sensor noise
SPIKE = 0.05   # a single frame changing less than this is tolerated inside a still stretch


def to_bgr(msg):
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = data.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
    if msg.encoding == 'mono8':
        return cv2.cvtColor(data.reshape(msg.height, msg.step)[:, :msg.width], cv2.COLOR_GRAY2BGR)
    raise ValueError(f'unsupported encoding {msg.encoding}')


def small_gray(img):
    return cv2.GaussianBlur(cv2.cvtColor(cv2.resize(img, (160, 90)), cv2.COLOR_BGR2GRAY), (3, 3), 0).astype(np.float32)


def sharpness(img):
    return float(cv2.Laplacian(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var())


def read_frames(bag):
    reader = rosbag2_py.SequentialReader()
    storage = 'sqlite3' if any(f.endswith('.db3') for f in os.listdir(bag)) else 'mcap'
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    while reader.has_next():
        _, raw, stamp = reader.read_next()
        yield stamp * 1e-9, to_bgr(deserialize_message(raw, Image))


def changed(a, b):
    """Fraction of pixels whose (blurred, downscaled) grey level changed by more than NOISE."""
    return float((np.abs(a - b) > NOISE).mean())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--still', type=float, default=0.005,
                    help='max fraction of pixels changed between consecutive frames to count as still')
    ap.add_argument('--hold', type=float, default=0.5, help='seconds the image must stay still')
    ap.add_argument('--change', type=float, default=0.01,
                    help='min fraction of pixels changed since the last kept frame to keep a new one')
    ap.add_argument('--min-sharpness', type=float, default=0.0, help='drop frames below this Laplacian variance')
    ap.add_argument('--review', help='folder for contact_sheet.jpg and frames.csv (default: <out>/../../review/<name>)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    name = os.path.basename(os.path.normpath(a.bag))
    review = a.review or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(a.out))), 'review',
                                      os.path.basename(os.path.normpath(a.out)))
    os.makedirs(review, exist_ok=True)

    rows, kept, run = [], [], []
    prev = last_kept = None
    motion = []
    spike = False
    n = 0

    def close_run():
        nonlocal last_kept
        if len(run) < 2 or run[-1][0] - run[0][0] < a.hold:
            return
        t, img, g = max(run, key=lambda r: sharpness(r[1]))
        s = sharpness(img)
        change = changed(g, last_kept) if last_kept is not None else 1.0
        path = ''
        if change >= a.change and s >= a.min_sharpness:
            path = f'{name}_{len(kept):04d}.jpg'
            cv2.imwrite(os.path.join(a.out, path), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            kept.append(img)
            last_kept = g
        rows.append(dict(t=round(t, 2), still_s=round(run[-1][0] - run[0][0], 2), sharpness=round(s, 1),
                         change=round(change, 4), kept=path))

    for t, img in read_frames(a.bag):
        n += 1
        g = small_gray(img)
        m = changed(g, prev) if prev is not None else 1.0
        motion.append(m)
        prev = g
        if m < a.still:
            run.append((t, img, g))
            spike = False
        elif run and not spike and m < SPIKE:
            spike = True  # one isolated flicker (exposure, a hand at the edge) does not end a still stretch
        else:
            close_run()
            run, spike = [], False
    close_run()

    with open(os.path.join(review, 'frames.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['t', 'still_s', 'sharpness', 'change', 'kept'])
        w.writeheader()
        w.writerows(rows)
    if kept:
        thumbs = [cv2.putText(cv2.resize(k, (320, int(320 * k.shape[0] / k.shape[1]))), str(i), (6, 22),
                              cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2) for i, k in enumerate(kept)]
        cols = 6
        thumbs += [np.zeros_like(thumbs[0])] * (-len(thumbs) % cols)
        sheet = np.vstack([np.hstack(thumbs[i:i + cols]) for i in range(0, len(thumbs), cols)])
        cv2.imwrite(os.path.join(review, 'contact_sheet.jpg'), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])
    q = np.percentile(motion[1:], [10, 50, 90, 99]) if len(motion) > 1 else []
    print(f'{n} frames, {len(rows)} still stretches, {len(kept)} kept -> {a.out}; review files in {review}')
    print('changed-pixel fraction per frame, percentiles 10/50/90/99:', ' '.join(f'{v:.4f}' for v in q))
    if n:
        print('image size:', img.shape[1], 'x', img.shape[0])


if __name__ == '__main__':
    main()
