# Proposal: Camera + YOLO integration (observe-only first)

**Status:** V0 + V1 approved 2026-11-05 (observe-only; Ultralytics first, ONNX-ready; classes/dataset undefined). V2–V5 still need separate plans and approval. Decisions: `docs/VISION.md`.
**Date:** 2026-11-05 · **Branch baseline:** `feature/roadmap-phases` @ `4707c30`

## 1. Readiness of the current software

| Area | State | Evidence |
|---|---|---|
| Display slot | Ready | `ui/cell_view.py`: 3D / Camera switch. `CameraView.set_frame(QImage)` and `set_detections([Detection])` paint letter-boxed frames, boxes and labels. The empty state says "chỉ quan sát". |
| Thread boundary | Ready | All cross-thread updates already go through Qt signals (`status_signal`, `joint_update_signal`). A `vision_signal` follows the same pattern. |
| Status language | Ready | `StatusChip` (painted lamp + value + tooltip) is reusable for Camera / YOLO chips. The run-conditions panel can show a read-only vision row later. |
| Offline development | Ready | `python3 -m kr810_gui.offline` has a sandbox. 304 pure tests run without hardware. The offline backend can host a synthetic camera. |
| Observer rule | Ready | Telemetry and visualization are observers, and contract tests enforce their import boundaries (`tests/test_visualization_architecture.py`). The same pattern applies to vision. |
| Libraries | Partial | OpenCV 4.5.4 and QtMultimedia are present. `ultralytics`, `onnxruntime` and `torch` are **missing**. |
| Hardware | Present, unverified | `/dev/video0`, `/dev/video1`, NVIDIA GTX 1650 (4 GB). Camera model, mounting and lighting are not yet recorded. |

**Verdict:** the GUI and architecture are ready to start Camera + YOLO development **in offline, observe-only mode**. Before code starts, the owner must:

1. Approve a new `kr810_gui/vision/` package and a new `settings/vision.py`. The current rules protect `settings/`.
2. Choose the inference runtime (see section 5).
3. Name the detection classes and provide test video or images.

## 2. Non-negotiable rules

- Vision is an **observer**. Nothing in `application/`, `tasks/`, `robot/`, `kord/` or `mqtt/` imports `vision/`. A contract test enforces this.
- Vision never starts, continues or releases motion, and never publishes MQTT.
- A future vision *gate* (for example "object present at source") lives in `RobotApplication`. It can only **block** a start and is shown in the run-conditions panel. It needs its own safety review and approval (phase V5).
- The GUI thread and the ROS executor must not be starved. Frames are dropped, never queued unboundedly.
- Offline results are never presented as lab measurements.

## 3. Architecture

```text
            ┌──────────────── vision process (optional, recommended) ────────────────┐
FrameSource ─► latest-frame slot (size 1, drop old) ─► Detector ─► VisionResult ───────┤
 (OpenCV /dev/videoN | video file | synthetic)          (YOLO | Null)                   │
            └────────────────────────────────────────────────────────────────────────┘
                                │  (downscaled frame + detections + timings)
                                ▼
                     VisionPipeline (thread in GUI process)
                                │  Qt signal vision_signal(VisionSnapshot)
                 ┌──────────────┼───────────────────────┐
                 ▼              ▼                       ▼
          CameraView      Header chips            Telemetry recorder
       (frame + boxes)  Camera · YOLO (fps, ms)  (per-cycle vision events, read-only)
```

### Package `kr810_gui/vision/` (new)

| Module | Responsibility |
|---|---|
| `types.py` | `Frame(image, seq, captured_at)`, `Detection(label, confidence, x, y, w, h)` normalized to 0..1, `VisionSnapshot(frame, detections, fps, capture_ms, infer_ms, source_state, model_name)` |
| `sources.py` | `FrameSource` protocol (`open`, `read`, `close`). `OpenCvSource(index or path)`, `FileSource(video or image folder)`, `SyntheticSource` (offline backend: drawn station + object) |
| `detectors.py` | `Detector` protocol (`load`, `detect(frame)`). `NullDetector`. `YoloDetector` (lazy import, optional dependency, model file from settings) |
| `pipeline.py` | Owns the worker. Latest-frame policy, rate limit (for example 10–15 Hz to the GUI), timings, error and reconnect states. Emits `VisionSnapshot` through a callback |
| `roi.py` | Station A/B regions in image coordinates (operator-calibrated, runtime data in `~/.config/kr810_control/vision_roi.json`). Pure helpers: "detections inside ROI" |

The UI keeps `CameraView` as is. The current `ui.cell_view.Detection` is replaced by `vision.types.Detection`, with a compatibility import.

### Isolation choice

YOLO inference holds the GIL and the GPU. **Recommended:** run source and detector in a **separate process** (`multiprocessing`, spawn), and send compressed or downscaled frames plus detections back over a pipe or queue. This keeps the GUI and the four-thread ROS executor responsive, and a model crash cannot take down the operator app. A thread-only variant is acceptable for the offline prototype (V1–V2) if measured latency on the GUI stays low.

## 4. Roadmap

| Phase | Deliverable | Runs on | Approval |
|---|---|---|---|
| **V0** | Decisions: camera model and mounting, classes, dataset, runtime, target fps / latency. Record them in PRODUCT.md (Evidence) and this proposal | — | Owner |
| **V1** | `vision/` skeleton: types, `FileSource` / `SyntheticSource`, `NullDetector`, pipeline with drop policy and timings. GUI wiring: `vision_signal`, CameraView frames, Camera chip. Contract tests (no control imports, no MQTT) | Offline only | Owner (new package + settings) |
| **V2** | `YoloDetector` on recorded video. Model loading off the GUI thread. fps / latency on the YOLO chip. Detection overlay. Separate-process mode | Offline (recorded video) | Owner (dependency choice) |
| **V3** | Telemetry: `vision` events per cycle (detections at source/destination ROI around grip and release). Extend `scripts/analyze_telemetry.py` (detection rate, latency distribution) for the thesis | Offline, then lab | Owner |
| **V4** | Real camera `/dev/videoN`, observe-only in the lab. ROI calibration UI for A/B. Reconnect handling. **No** influence on motion | Lab, robot idle or normal operation | Owner + physical test plan entry |
| **V5** (optional) | Vision *gate* proposal: for example, block start when no object is detected at the source ROI. Implemented in `RobotApplication` with tests, shown in run conditions. Can only block | Offline, then T-plan | Separate safety review |

## 5. Dependency options (decide in V0)

| Option | Pros | Cons |
|---|---|---|
| `ultralytics` (+ torch CUDA) | Fastest path to training and inference, good tooling | Large install, torch + CUDA version pinning on Ubuntu 22.04 |
| `onnxruntime-gpu` + exported `.onnx` | Small runtime, stable API, works in a separate process | Export step; NMS / post-processing written by us |
| OpenCV DNN (`cv2.dnn`, already 4.5.4) | Zero new dependency | Old OpenCV: limited YOLOv8+ support, CPU only unless rebuilt |

A GTX 1650 (4 GB) runs YOLOv8n / YOLO11n at 640 px in real time on GPU. Measure in V2.

## 6. Tests to write first (V1)

- `tests/test_vision_architecture.py`: `vision/` imports no `application`, `tasks`, `robot`, `kord`, `mqtt`, `paho`. `application/` and `tasks/` import no `vision`.
- Pipeline drop policy: a slow detector never makes the queue grow, and the GUI receives the newest frame.
- Normalized detection validation and ROI membership.
- Offline: synthetic source + NullDetector deliver snapshots at the configured rate, and shutdown joins cleanly.

## 7. Open questions for the owner

1. Which objects and classes should YOLO detect, and is there labelled data?
2. One camera (overview) or one per station?
3. Is a vision gate (V5) part of the thesis, or is observe-only plus telemetry enough?
4. Preferred runtime: ultralytics or ONNX?
