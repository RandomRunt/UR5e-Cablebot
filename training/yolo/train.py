#!/usr/bin/env python3
"""Train the Cablebot YOLO detector with extra lighting augmentation.

    PYTHONPATH=~/cablebot_yolo_train/py /usr/bin/python3 training/yolo/train.py NAME \
        [--model PATH] [--epochs 60] [--lr0 0.001] [--no-lighting] [key=value ...]

Defaults fine-tune the deployed model (cablebot_perception/models/cablebot_yolo.pt) on
<data>/dataset/data.yaml (training/yolo/build_dataset.py) with the settings of Safwan's deployed run
(rotation_experiment: imgsz 640, batch 16, degrees 180, hsv 0.015/0.7/0.4, mosaic, fliplr) plus:
  - hsv_v 0.5 (was 0.4)
  - Lighting (below): gamma, contrast, colour temperature, a soft shadow/light gradient, a glare
    spot and sensor noise, each applied at random to training images only (validation is untouched).
Extra key=value arguments go to Ultralytics' train() (e.g. epochs=100 model=yolo26n.pt lr0=0.01).
Runs are written to ~/cablebot_yolo_train/runs/NAME. Nothing in the repository is changed.
"""
import argparse
import math
import random
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[2]
DEPLOYED = REPO / 'src/cablebot_perception/cablebot_perception/models/cablebot_yolo.pt'


class Lighting:
    """Photometric lighting changes (boxes unchanged). Works on the BGR uint8 'img' of a sample."""

    def __init__(self, p=0.8):
        self.p = p

    def __call__(self, labels):
        if random.random() > self.p:
            return labels
        img = labels['img'].astype(np.float32) / 255.0
        h, w = img.shape[:2]
        if random.random() < 0.5:   # gamma 0.5..2 (log-uniform): darker or brighter mid-tones
            img = img ** math.exp(random.uniform(math.log(0.5), math.log(2.0)))
        if random.random() < 0.5:   # contrast 0.6..1.4 about the mean
            m = img.mean()
            img = (img - m) * random.uniform(0.6, 1.4) + m
        if random.random() < 0.3:   # colour temperature: warm (more red) or cool (more blue) light
            t = random.uniform(-0.15, 0.15)
            img *= np.array([1 - t, 1.0, 1 + t], np.float32)   # B, G, R
        if random.random() < 0.3:   # soft light falloff / shadow across the image
            angle = random.uniform(0, 2 * math.pi)
            yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
            ramp = (xx / w - 0.5) * math.cos(angle) + (yy / h - 0.5) * math.sin(angle)
            ramp = (ramp - ramp.min()) / max(float(np.ptp(ramp)), 1e-6)
            img *= (random.uniform(0.4, 0.8) + (1 - random.uniform(0.4, 0.8)) * ramp)[..., None] + 0.2
        if random.random() < 0.2:   # glare: a bright soft spot (overhead lights on the box top)
            cx, cy, r = random.uniform(0, w), random.uniform(0, h), random.uniform(0.05, 0.25) * max(h, w)
            yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
            img += random.uniform(0.2, 0.6) * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * r * r))[..., None]
        if random.random() < 0.2:   # sensor noise (worse in dim light)
            img += np.random.normal(0, random.uniform(0.005, 0.025), img.shape).astype(np.float32)
        labels['img'] = np.clip(img * 255.0, 0, 255).astype(np.uint8)
        return labels


def lighting_trainer():
    from ultralytics.models.yolo.detect import DetectionTrainer

    class LightingTrainer(DetectionTrainer):
        """Adds Lighting just before the final formatting step of the training transforms. The
        dataset rebuilds its transforms when mosaic is closed; the wrapper keeps Lighting then."""

        def build_dataset(self, img_path, mode='train', batch=None):
            dataset = super().build_dataset(img_path, mode, batch)
            if mode == 'train':
                build = dataset.build_transforms

                def with_lighting(hyp=None):
                    transforms = build(hyp)
                    transforms.insert(len(transforms.transforms) - 1, Lighting())
                    return transforms

                dataset.build_transforms = with_lighting
                dataset.transforms = with_lighting(self.args)
            return dataset

    return LightingTrainer


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name')
    ap.add_argument('--data', default=str(Path.home() / 'cablebot_yolo_data/dataset/data.yaml'))
    ap.add_argument('--model', default=str(DEPLOYED))
    ap.add_argument('--epochs', type=int, default=60)
    ap.add_argument('--lr0', type=float, default=0.001)
    ap.add_argument('--no-lighting', action='store_true', help='plain Ultralytics augmentation (comparison run)')
    ap.add_argument('--preview', type=int, default=0, help='only save N augmented training images and exit')
    ap.add_argument('extra', nargs='*', help='key=value passed to train()')
    a = ap.parse_args()
    if a.preview:
        return preview(a)

    from ultralytics import YOLO
    args = dict(data=a.data, epochs=a.epochs, imgsz=640, batch=16, device=0, workers=4, seed=0,
                optimizer='AdamW', lr0=a.lr0, warmup_epochs=1, close_mosaic=10, patience=0,
                degrees=180, hsv_h=0.015, hsv_s=0.7, hsv_v=0.5, fliplr=0.5, mosaic=1.0,
                project=str(Path.home() / 'cablebot_yolo_train/runs'), name=a.name, exist_ok=False)
    for item in a.extra:
        key, value = item.split('=', 1)
        args[key] = type(args[key])(value) if key in args and not isinstance(args[key], str) else value
    trainer = None if a.no_lighting else lighting_trainer()
    YOLO(a.model).train(trainer=trainer, **args)


def preview(a):
    """Save augmented training images (Lighting only) to check the augmentation looks plausible."""
    out = Path.home() / 'cablebot_yolo_train/runs/lighting_preview'
    out.mkdir(parents=True, exist_ok=True)
    images = sorted((Path(a.data).parent / 'images/train').glob('*.jpg'))
    random.seed(1)
    tiles = []
    for img in random.sample(images, min(a.preview, len(images))):
        src = cv2.resize(cv2.imread(str(img)), (320, 240))
        aug = Lighting(p=1.0)({'img': src.copy()})['img']
        tiles.append(np.hstack([src, aug]))
    tiles += [np.zeros_like(tiles[0])] * (-len(tiles) % 2)
    sheet = np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)])
    cv2.imwrite(str(out / 'preview.jpg'), sheet, [cv2.IMWRITE_JPEG_QUALITY, 80])
    print(f'{out / "preview.jpg"}: original | augmented pairs')


if __name__ == '__main__':
    main()
