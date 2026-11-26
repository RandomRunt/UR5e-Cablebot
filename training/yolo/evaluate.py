#!/usr/bin/env python3
"""Compare YOLO models per data source and under fixed lighting changes of the validation images.

    PYTHONPATH=~/cablebot_yolo_train/py /usr/bin/python3 training/yolo/evaluate.py MODEL.pt [MODEL.pt ...]
        [--dataset ~/cablebot_yolo_data/dataset] [--out results.csv]

For every model: mAP50 / mAP50-95 on each val_<source>.yaml (training/yolo/build_dataset.py), and on
all validation images after each lighting change below (written once to <dataset>/../eval_lighting/).
The lighting changes are of the same kinds the training augmentation uses, so they favour a model
trained with it; the phone source (real other light and surface) is the independent check.
The first model is the reference; later rows show the change against it.
"""
import argparse
import csv
import shutil
from pathlib import Path

import cv2
import numpy as np

NAMES = ['usb_a_connector', 'rj45_connector', 'usb_a_port', 'rj45_port']


def gamma(g):
    return lambda f: f ** g


def gradient(f):
    h, w = f.shape[:2]
    return f * np.linspace(0.35, 1.0, w, dtype=np.float32)[None, :, None]


def glare(f):
    h, w = f.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    r = 0.2 * max(h, w)
    return f + 0.5 * np.exp(-((xx - 0.4 * w) ** 2 + (yy - 0.4 * h) ** 2) / (2 * r * r))[..., None]


VARIANTS = {
    'dark': lambda f: gamma(1.8)(f) * 0.6,                       # dim room
    'bright': lambda f: f * 1.5 + 0.05,                          # overexposed / strong light
    'low_contrast': lambda f: (f - f.mean()) * 0.5 + f.mean(),   # flat, hazy light
    'warm': lambda f: f * np.array([0.8, 1.0, 1.15], np.float32),  # tungsten (BGR)
    'cool': lambda f: f * np.array([1.15, 1.0, 0.85], np.float32),
    'shadow': gradient,                                          # light falling off across the view
    'glare': glare,                                              # bright spot
}


def variant_sets(dataset):
    """Write each lighting variant of all validation images once; returns {name: yaml path}."""
    root = dataset.parent / 'eval_lighting'
    stamp = (dataset / '.generated').stat().st_mtime
    marker = root / '.source_mtime'
    if root.exists() and (not marker.exists() or float(marker.read_text()) != stamp):
        shutil.rmtree(root)   # dataset rebuilt since: regenerate
    sets = {}
    for name, change in VARIANTS.items():
        d = root / name
        sets[name] = d / 'data.yaml'
        if sets[name].exists():
            continue
        (d / 'images/val').mkdir(parents=True, exist_ok=True)
        (d / 'labels/val').mkdir(parents=True, exist_ok=True)
        for img in sorted((dataset / 'images/val').glob('*.jpg')):
            f = cv2.imread(str(img)).astype(np.float32) / 255.0
            out = np.clip(change(f) * 255.0, 0, 255).astype(np.uint8)
            cv2.imwrite(str(d / 'images/val' / img.name), out, [cv2.IMWRITE_JPEG_QUALITY, 95])
            shutil.copy(dataset / 'labels/val' / f'{img.stem}.txt', d / 'labels/val')
        sets[name].write_text(f'path: {d}\ntrain: images/val\nval: images/val\nnames:\n'
                              + ''.join(f'  {i}: {n}\n' for i, n in enumerate(NAMES)))
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.write_text(str(stamp))
    return sets


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('models', nargs='+')
    ap.add_argument('--dataset', default=str(Path.home() / 'cablebot_yolo_data/dataset'))
    ap.add_argument('--out', default=str(Path.home() / 'cablebot_yolo_train/eval/results.csv'))
    a = ap.parse_args()
    from ultralytics import YOLO

    dataset = Path(a.dataset).expanduser()
    sets = {p.stem[4:]: p for p in sorted(dataset.glob('val_*.yaml'))}
    sets['all'] = dataset / 'data.yaml'
    sets.update({f'light:{k}': v for k, v in variant_sets(dataset).items()})
    rows = []
    for model_path in a.models:
        model = YOLO(model_path)
        for set_name, yaml_path in sets.items():
            r = model.val(data=str(yaml_path), imgsz=640, batch=16, device=0, plots=False, verbose=False,
                          project=str(Path.home() / 'cablebot_yolo_train/eval/runs'), name='val', exist_ok=True)
            per_class = {NAMES[c]: round(float(r.box.maps[c]), 3) for c in r.box.ap_class_index}   # maps: per class index
            rows.append(dict(model=model_path, set=set_name, mAP50=round(float(r.box.map50), 3),
                             mAP50_95=round(float(r.box.map), 3), **{f'{n}_mAP50_95': per_class.get(n, '') for n in NAMES}))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    reference = {r['set']: r for r in rows if r['model'] == a.models[0]}
    labels = {m: f'M{i}' for i, m in enumerate(a.models)}
    for m, label in labels.items():
        print(f'{label}: {m}')
    for metric in ('mAP50', 'mAP50_95'):
        print(f'\n{"set":20}' + ''.join(f'{labels[m] + " " + metric:>22}' for m in a.models))
        for set_name in sets:
            cells = []
            for m in a.models:
                r = next(r for r in rows if r['model'] == m and r['set'] == set_name)
                delta = '' if m == a.models[0] else f' ({r[metric] - reference[set_name][metric]:+.3f})'
                cells.append(f'{r[metric]:.3f}{delta}')
            print(f'{set_name:20}' + ''.join(f'{c:>22}' for c in cells))
    print(f'\nper class and mAP50: {a.out}')


if __name__ == '__main__':
    main()
