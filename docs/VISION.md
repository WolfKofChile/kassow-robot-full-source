# Vision subsystem (observe-only)

**Phase:** V0 + V1 approved and implemented 2026-11-05 (offline, observe-only). V2–V5 need separate plans and approval.
Proposal: [proposals/2026-11-05-camera-yolo-integration.md](proposals/2026-11-05-camera-yolo-integration.md).

## V0 decisions

| Topic | Decision |
|---|---|
| Role | **Observe only**, with one approved exception: the camera-pick path ([spec](superpowers/specs/2026-12-08-camera-pick-design.md)). There, `application/core.py` drives the separate-venv worker through `vision/worker_client.py` (pixels only), and the pure-NumPy `camera_pick/` package turns pixels into robot targets behind its own gates. Nothing else in `application/`, `tasks/`, `robot/`, `kord/`, `mqtt/` imports `vision/` (contract test). |
| Detector runtime | Ultralytics YOLO for research. The `Detector` abstraction keeps ONNX Runtime as a drop-in alternative (`KR810_VISION_DETECTOR=onnx`). |
| Classes / dataset | **Not defined yet.** Classes are configuration (`KR810_VISION_CLASSES`). Unknown ids are shown as `class_<id>`. No training data is assumed. |
| Environments | The ROS 2 Humble / app Python keeps NumPy 1.21.5, OpenCV 4.5.4 and PySide6 unchanged. YOLO dependencies live in a **separate virtualenv** (`scripts/setup_vision_env.sh`, `requirements-vision.txt`, no system site-packages) and will run in a **worker process** (V2). |
| Sources | `synthetic` (offline, with ground truth), `file:` video, `folder:` images. `usb:<index>` is implemented but refused unless `KR810_VISION_ALLOW_USB=1`. |
| Threads | Capture and inference run on worker threads with a one-slot latest-frame buffer: stale frames are overwritten, never queued. The GUI receives snapshots only through a Qt signal, rate-limited to `KR810_VISION_UI_FPS`. |
| Data model | `BoundingBox` (normalized 0..1), `Detection` (label, confidence, class id, source), `Frame` (BGR image, seq, monotonic + wall timestamps), `VisionSnapshot` (state, fps, inference/latency ms, dropped frames). |
| Calibration | `vision/calibration.py`: camera intrinsics and an image → table-plane homography as extension points for analysis. **Not wired to motion.** |

## V1 implementation map

| Module | Responsibility |
|---|---|
| `kr810_gui/settings/vision.py` | `VisionConfig` from `KR810_VISION_*`, strict validation |
| `kr810_gui/vision/types.py` | `BoundingBox`, `Detection`, `Frame`, `VisionSnapshot`, `ClassCatalog` |
| `kr810_gui/vision/sources.py` | `SyntheticSource`, `VideoFileSource`, `ImageFolderSource`, guarded `UsbCameraSource`, `make_source` |
| `kr810_gui/vision/detectors.py` | `Detector` protocol, `NullDetector`, `SimulatedDetector`, `make_detector` (Ultralytics/ONNX → `DetectorUnavailable` until V2) |
| `kr810_gui/vision/pipeline.py` | `LatestSlot`, `VisionPipeline` (capture + inference threads, latest-frame only, rate-limited publishing) |
| `kr810_gui/vision/calibration.py` | `CameraIntrinsics`, `PlanarHomography` (analysis only) |
| `kr810_gui/ui/vision_bridge.py` | `VisionController` / `VisionBridge`: Qt signal hand-off, BGR → QImage copy, Camera chip |
| `kr810_gui/ui/cell_view.py` | `CameraView` paints frames and boxes |

Tests: `tests/test_vision_*.py`, `tests/test_ui_vision_bridge.py`. `tests/test_vision_architecture.py` enforces the import boundaries.

## Hardware on the lab machine (recorded 2026-11-05, not opened)

`/dev/video0`, `/dev/video1`, NVIDIA GeForce GTX 1650 (4 GB). OpenCV 4.5.4, NumPy 1.21.5. Ultralytics, torch and onnxruntime are not installed in the app environment, and they must not be installed there.

## Running offline

```bash
python3 -m kr810_gui.offline --vision synthetic --detector simulated   # moving object with simulated boxes
python3 -m kr810_gui.offline --vision file:/path/to/video.mp4           # recorded video, no detector
```

Simulated detections are labelled "giả lập". They are ground truth from the synthetic scene, not model output, and must never be reported as detection results.

## Configuration

See `.env.example` (`KR810_VISION_*`). An invalid value stops startup with a `ValueError`.
