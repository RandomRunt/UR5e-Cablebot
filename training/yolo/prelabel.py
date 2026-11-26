#!/usr/bin/env python3
"""Pre-label images with the current Cablebot YOLO model, for correcting in X-AnyLabeling.

    PYTHONPATH=~/cablebot_yolo_train/py /usr/bin/python3 training/yolo/prelabel.py IMAGES_DIR LABELS_DIR \
        [--model PATH] [--conf 0.25] [--device 0]

Writes one YOLO txt per image (class cx cy w h, normalised) into LABELS_DIR, plus
classes.txt and prelabel_summary.csv (detections per image and class, lowest confidence).
The confidence is deliberately low: wrong boxes are quicker to delete than missing ones to draw.
"""
import argparse
import csv
from pathlib import Path

from ultralytics import YOLO

DEFAULT_MODEL = str(Path(__file__).resolve().parents[2]
                    / 'src/cablebot_perception/cablebot_perception/models/cablebot_yolo.pt')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('images')
    ap.add_argument('labels')
    ap.add_argument('--model', default=DEFAULT_MODEL)
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--device', default='0')
    a = ap.parse_args()
    out = Path(a.labels)
    out.mkdir(parents=True, exist_ok=True)
    model = YOLO(a.model)
    names = model.names
    (out / 'classes.txt').write_text(''.join(f'{names[i]}\n' for i in sorted(names)))
    rows = []
    images = sorted(p for p in Path(a.images).iterdir() if p.suffix.lower() in ('.jpg', '.jpeg', '.png') and 'contact_sheet' not in p.name)
    for r in model.predict([str(p) for p in images], device=a.device, conf=a.conf, imgsz=640,
                           stream=True, verbose=False):
        stem = Path(r.path).stem
        lines, counts, low = [], {n: 0 for n in names.values()}, 1.0
        for c, xywhn, conf in zip(r.boxes.cls.tolist(), r.boxes.xywhn.tolist(), r.boxes.conf.tolist()):
            lines.append(f'{int(c)} ' + ' '.join(f'{v:.6f}' for v in xywhn))
            counts[names[int(c)]] += 1
            low = min(low, conf)
        (out / f'{stem}.txt').write_text('\n'.join(lines) + ('\n' if lines else ''))
        rows.append(dict(image=Path(r.path).name, detections=len(lines),
                         lowest_conf=round(low, 2) if lines else '', **counts))
    with open(out / 'prelabel_summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['image', 'detections', 'lowest_conf', *names.values()])
        w.writeheader()
        w.writerows(rows)
    empty = sum(1 for r in rows if r['detections'] == 0)
    totals = {n: sum(r[n] for r in rows) for n in names.values()}
    print(f'{len(rows)} images -> {out}; {empty} with no detections; totals {totals}')


if __name__ == '__main__':
    main()
