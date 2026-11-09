# Cablebot YOLO26n checkpoint

`cablebot_yolo.pt` is copied unchanged from `vision/yolo` commit `ccef9b7`.
SHA256: `69773f19c66466524f93fe35e025ce57a566867182a06bbe6c295fdf9c938e08`.

It is a 5,449,157-byte PyTorch checkpoint (2,535,344 parameters), with four
axis-aligned detection classes: `usb_a_connector`, `rj45_connector`,
`usb_a_port`, `rj45_port`. It supplies class, confidence and pixel box, not pose.

Saved 2026-11-03 with Ultralytics 8.4.197; the isolated worker was also checked
with 8.4.173. Saved best-checkpoint mAP50 0.95833 / mAP50-95 0.74693 are training
metadata, not independently reproduced validation. Dataset/splits are absent.
The checkpoint records 50 epochs, imgsz 640 and zero rotation augmentation.

Recorded-image checks found clear-view detections and rotation-dependent
misses/misclassifications, including connectors labelled as ports. In YOLO mode,
staging keeps geometric box/pose/yaw/depth checks and withholds unmatched or
ambiguous observations; it does not replace missing poses with bounding-box
centres. Train/evaluate rotated and oblique views before physical deployment.
Keyed plug heading, grasp accuracy, retained grip and insertion are unverified.

See `docs/PICKUP_TESTING.md` for backend selection and worker dependencies.
