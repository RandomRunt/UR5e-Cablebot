# YOLO detector training (lighting robustness)

Scripts to extend the labelled data and retrain the Cablebot detector
(`src/cablebot_perception/cablebot_perception/models/cablebot_yolo.pt`, YOLO26n, four classes:
`usb_a_connector`, `rj45_connector`, `usb_a_port`, `rj45_port`). Data, runs and environments stay
outside git.

## Locations

| What | Where |
|---|---|
| Labelled data | `~/cablebot_yolo_data/` (`images/<source>/` with X-AnyLabeling JSON; Safwan's YOLO-format set in `safwan/plz_save_me/dataset/`) |
| Built dataset | `~/cablebot_yolo_data/dataset/` (made by `build_dataset.py`, rebuilt every run) |
| Runs, evaluation | `~/cablebot_yolo_train/runs/<name>/`, `~/cablebot_yolo_train/eval/` |
| Training environment | Ultralytics 8.4.197 in `~/cablebot_yolo_train/py` on the CUDA PyTorch in `~/.local` |
| Labelling tool | X-AnyLabeling in `~/cablebot_yolo_train/.venv-label` |

Training environment (once; ~9 MB, no dependency changes):
```bash
python3 -m pip install --no-deps --target ~/cablebot_yolo_train/py ultralytics==8.4.197
```
Every training/evaluation command below runs with `PYTHONPATH=$HOME/cablebot_yolo_train/py /usr/bin/python3`.

## Workflow

1. **New frames from a rosbag** (D435 colour; the arm still, objects moved by hand). Keeps the
   sharpest frame of each settled arrangement; check `review/<name>/contact_sheet.jpg`:
   ```bash
   source /opt/ros/humble/setup.bash
   PYTHONNOUSERSITE=1 /usr/bin/python3 training/yolo/extract_frames.py BAG_DIR ~/cablebot_yolo_data/images/<name>
   ```
2. **Pre-label** with the current model (wrong boxes are quicker to delete than missing ones to draw):
   ```bash
   PYTHONPATH=$HOME/cablebot_yolo_train/py /usr/bin/python3 training/yolo/prelabel.py \
       ~/cablebot_yolo_data/images/<name> ~/cablebot_yolo_data/labels/<name>
   ~/cablebot_yolo_train/.venv-label/bin/xanylabeling convert --task yolo2xlabel --mode detect ...   # or label from scratch
   ```
3. **Label** in X-AnyLabeling (R draws a box, Ctrl+J edit mode, D/A next/previous, autosave on):
   ```bash
   ~/cablebot_yolo_train/.venv-label/bin/xanylabeling --no-auto-update-check --autosave \
       --labels usb_a_connector,rj45_connector,usb_a_port,rj45_port --filename ~/cablebot_yolo_data/images/<name>
   ```
   Conventions: tight boxes; a port with a cable plugged in gets **no** box (the mission remembers
   the ports it filled); cable connector boxes as in Safwan's set (plug head and the start of the
   boot); objects cut off at the image edge are boxed to the edge.
4. **Build the dataset** (add a new JSON source and its fixed validation images to `JSON_VAL` in
   `build_dataset.py` first; pick whole arrangements for validation, never neighbouring frames):
   ```bash
   /usr/bin/python3 training/yolo/build_dataset.py
   ```
5. **Train** (default: fine-tune the deployed model, 60 epochs, AdamW lr0 0.001, with the
   `Lighting` augmentation; `--preview 12` saves augmented examples first):
   ```bash
   PYTHONPATH=$HOME/cablebot_yolo_train/py /usr/bin/python3 training/yolo/train.py NAME
   ```
6. **Evaluate** against the deployed model (first model = reference): per source and under fixed
   lighting changes of all validation images:
   ```bash
   PYTHONPATH=$HOME/cablebot_yolo_train/py /usr/bin/python3 training/yolo/evaluate.py \
       src/cablebot_perception/cablebot_perception/models/cablebot_yolo.pt ~/cablebot_yolo_train/runs/NAME/weights/best.pt
   ```
7. **Deploy** only a model that is not worse on `safwan` and better on `phone` and the lighting
   sets: copy its `best.pt` over `cablebot_yolo.pt`, rebuild `cablebot_perception`, and check it on
   the real D435 before relying on it.

## Data sources (2026-11-26)

| Source | Images (train/val) | Content |
|---|---|---|
| `safwan` | 100 / 25 | D435 lab frames, cables on the table and the 2-port box; his split kept (frames 0.5 s apart, so neighbours may sit on both sides: its scores are optimistic) |
| `phone` | 15 / 4 | Phone photos of the 2-port box on a different wooden surface and light; ports only |
| `ports_Z_-80` | 49 / 12 | D435 bag of the 2-port box moved by hand, some cables plugged in; ports, 4 loose RJ45 plugs |

Not covered yet: the 7-port RJ45 box, and D435 images under different real lighting (lamps,
blinds, evening). Those are the most useful next data; label them as a new source with its own
validation images so they also serve as an independent lighting test.
