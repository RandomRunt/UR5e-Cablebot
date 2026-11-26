#!/usr/bin/env python3
"""Build the combined YOLO train/val dataset from every labelled source.

    /usr/bin/python3 training/yolo/build_dataset.py [--data ~/cablebot_yolo_data]

Sources (paths relative to --data):
  safwan        safwan/plz_save_me/dataset: YOLO format with its own train/val split, kept as is
                (so the current model's 0.968 mAP50 on that val set stays comparable).
  phone         images/phone: X-AnyLabeling JSON next to each image (phone photos, other surface/light).
  ports_Z_-80   images/ports_Z_-80: X-AnyLabeling JSON (D435 bag frames, port box moved by hand).
For the JSON sources the validation images are fixed below: whole arrangements, so a near-duplicate
frame never sits on both sides. An image without boxes is kept as a negative (empty label file).

Writes <data>/dataset/: images/{train,val} (symlinks, named <source>__<file>), labels/{train,val},
data.yaml (all sources) and val_<source>.yaml with per_source/<source>/ (one source's val images),
for per-source evaluation. The dataset folder is rebuilt from scratch on every run.
"""
import argparse
import json
import shutil
from collections import Counter
from pathlib import Path

NAMES = ['usb_a_connector', 'rj45_connector', 'usb_a_port', 'rj45_port']   # the deployed model's order
JSON_VAL = {
    'phone': {'phone_wood_003', 'phone_wood_006', 'phone_wood_011', 'phone_wood_014'},
    # Two runs of consecutive frames: box only (both port types), then cables plugged/loose.
    'ports_Z_-80': {f'ports_Z_-80_{i:04d}' for i in list(range(12, 18)) + list(range(49, 55))},
}
YOLO_SOURCES = {'safwan': 'safwan/plz_save_me/dataset'}


def json_to_yolo(js):
    w, h = js['imageWidth'], js['imageHeight']
    lines = []
    for s in js['shapes']:
        if s['shape_type'] != 'rectangle' or s['label'] not in NAMES:
            raise ValueError(f"unexpected shape {s['shape_type']} / label {s['label']}")
        xs = [min(max(p[0], 0), w) for p in s['points']]
        ys = [min(max(p[1], 0), h) for p in s['points']]
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        if x1 - x0 < 2 or y1 - y0 < 2:
            raise ValueError(f'box smaller than 2 px: {s["points"]}')
        lines.append(f'{NAMES.index(s["label"])} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} '
                     f'{(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}')
    return lines


def check_yolo(text, where):
    lines = [l.strip() for l in text.splitlines() if l.strip()]
    for line in lines:
        v = line.split()
        if len(v) != 5 or not v[0].isdigit() or int(v[0]) >= len(NAMES) or not all(0 <= float(x) <= 1 for x in v[1:]):
            raise SystemExit(f'{where}: bad label line {line!r}')
    return lines


def items(data):
    """(source, split, image path, label lines) for every labelled image."""
    for source, rel in YOLO_SOURCES.items():
        root = data / rel
        for split in ('train', 'val'):
            for img in sorted((root / 'images' / split).glob('*.jpg')):
                label = root / 'labels' / split / f'{img.stem}.txt'
                if not label.exists():
                    raise SystemExit(f'no label file for {img}')
                yield source, split, img, check_yolo(label.read_text(), label)
    for source, val in JSON_VAL.items():
        images = sorted((data / 'images' / source).glob('*.jpg'))
        missing = val - {p.stem for p in images}
        if missing:
            raise SystemExit(f'validation images not found: {sorted(missing)}')
        for img in images:
            js = img.with_suffix('.json')
            if not js.exists():
                raise SystemExit(f'no label file for {img} (open it in X-AnyLabeling first)')
            try:
                lines = json_to_yolo(json.loads(js.read_text()))
            except ValueError as ex:
                raise SystemExit(f'{js}: {ex}')
            yield source, 'val' if img.stem in val else 'train', img, lines


def yaml_text(path, val):
    return (f'path: {path}\ntrain: images/train\nval: {val}\nnames:\n'
            + ''.join(f'  {i}: {n}\n' for i, n in enumerate(NAMES)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', default=str(Path.home() / 'cablebot_yolo_data'))
    a = ap.parse_args()
    data = Path(a.data).expanduser()
    out = data / 'dataset'
    if out.exists():
        if not (out / '.generated').exists():
            raise SystemExit(f'{out} exists and was not made by this script; not touching it')
        shutil.rmtree(out)
    out.mkdir(parents=True)
    (out / '.generated').write_text('made by training/yolo/build_dataset.py; rebuilt on every run\n')

    counts = Counter()
    sources = [*YOLO_SOURCES, *JSON_VAL]
    for source, split, img, lines in items(data):
        name = f'{source}__{img.name}'
        dirs = [out]
        if split == 'val':
            dirs.append(out / 'per_source' / source)
        for d in dirs:
            (d / 'images' / split).mkdir(parents=True, exist_ok=True)
            (d / 'labels' / split).mkdir(parents=True, exist_ok=True)
            (d / 'images' / split / name).symlink_to(img)
            (d / 'labels' / split / f'{Path(name).stem}.txt').write_text(''.join(l + '\n' for l in lines))
        counts[split, source, 'images'] += 1
        counts[split, source, 'negatives'] += not lines
        for line in lines:
            counts[split, source, NAMES[int(line.split()[0])]] += 1

    (out / 'data.yaml').write_text(yaml_text(out, 'images/val'))
    for source in sources:
        (out / f'val_{source}.yaml').write_text(yaml_text(out / 'per_source' / source, 'images/val'))
    cols = ['images', 'negatives', *NAMES]
    print(f'{"split":6} {"source":12} ' + ' '.join(f'{c:>15}' for c in cols))
    for split in ('train', 'val'):
        for source in sources:
            print(f'{split:6} {source:12} ' + ' '.join(f'{counts[split, source, c]:>15}' for c in cols))
    print(f'-> {out / "data.yaml"} (+ val_<source>.yaml)')


if __name__ == '__main__':
    main()
