# Product

<!-- impeccable:product-schema 1 -->

## Platform

desktop

<!-- Not one of web/ios/android/adaptive: this is a native PySide6 (Qt 6) desktop
application on Ubuntu 22.04 + ROS 2 Humble. Follow Qt/desktop conventions, not
web or mobile ones. -->

## Users

- **Lab operator at the cell.** Stands near the physical KR810 while working with it: teaches the four poses (A', A, B', B), jogs, arms the MQTT trigger, confirms and starts EXPORT (A → B) / IMPORT (B → A) cycles, watches progress, and aborts when needed. Their attention is split between the screen and a moving robot.
- **Thesis author / researcher.** Runs repeated cycles and experiments (real cell and offline simulator), collects per-cycle telemetry, and analyzes cycle time, ISO 9283 AP/RP, latency, and reliability.

## Product Purpose

KR810 Control is the operator GUI and process orchestration for a real Kassow KR810 7-axis cobot with an OnRobot Quick Changer and 3FG25 gripper, doing bidirectional pick-and-place between two stations. A cycle starts either from an operator confirmation or from an MQTT trigger (default `MASTER = CONVOFF` from an ESP32 sensor) and publishes a completion (default `MASTER = CONVON`).

Thesis comes first: the product has to show that the ROS 2 + KORD + MQTT control chain works and produce trustworthy measurements. It is also expected to stay in use in the lab after the thesis, so reliability and clarity matter beyond the demo.

Success means the operator always knows what state the cell is in and what the next command will do, no motion happens without explicit intent, and every cycle leaves a telemetry record the analysis can trust.

## Positioning

A safety-honest operator layer on a real cobot cell: physical arrival is confirmed from direct KORD realtime feedback, never assumed from a ROS service response. The same application core runs on the real robot (`RosNode`) and on a simulated cell (`OfflineBackend`), so behavior can be proven offline before anyone proposes a physical test.

## Operating Context

- Ubuntu 22.04 lab machine with ROS 2 Humble, a local Mosquitto broker, KORD C++ realtime stream, an ESP32 sensor, and a (currently simulated) PLC/conveyor peer.
- Launch: `bash run_phase1.sh` (real robot) or `python3 -m kr810_gui.offline` (simulated cell, with a simulated ESP32 trigger button).
- The Teach Pendant and hardware E-stop live alongside the GUI and keep authority over it.
- Runtime data: taught points `~/.config/kr810_control/phase1_points.json` (safety-critical), MQTT route `~/.config/kr810_control/mqtt_flow.json`, telemetry `~/.local/share/kr810_control/telemetry/<date>/<cycle>.jsonl`.
- Procedures: `docs/EXPERIMENT_PLAN.md`, `docs/ROADMAP.md`, `docs/APP_OVERVIEW.md`.

## Capabilities and Constraints

- Panels: status, process controls, teach controls, MQTT panel, history, plus an independent VTK 3D visualization (observer only).
- Motion policy: MoveJoint for transfer, MoveLinear for approach/retract; MoveIt is deliberately postponed and MoveJoint transfer is not collision-checked.
- HOME is `[0, 0, 0, 90, 0, 90, 0]` degrees. Start-pose gate: within 3.0° of HOME or the source approach.
- Gripper completion does not prove an object was gripped (no physical feedback configured).
- **Safety semantics the UI must never blur:**
  - **ĐIỀU KHIỂN / APP ENABLE** is a software command gate, not a safety-rated enable.
  - **DỪNG TÁC VỤ / ABORT** blocks further task steps and stops jog. It is not an emergency stop and does not cancel motion the controller already accepted.
  - Every robot run needs explicit operator confirmation, and the dialog defaults to *No*.
  - Offline simulation results must never be presented as robot measurements.
  - Telemetry and visualization observe only and never change control flow.
- Terminology: EXPORT = A → B, IMPORT = B → A; A'/B' = approach poses; arming = waiting for the MQTT trigger.
- Operator-facing labels are in Vietnamese; log and backend messages are mostly English (recorded from the repo, not re-confirmed in this interview).
- **Undecided:** whether the GUI will be used on a touchscreen or with gloves, and whether state has to be readable from across the cell. Do not assume either way.

- **Vision (approved 2026-11-05, V0 + V1 only):** camera + detector subsystem that only observes. Ultralytics YOLO for research, behind an abstraction that can switch to ONNX Runtime. Object classes and dataset are **not defined yet**: classes are configuration, and no training data is assumed. YOLO dependencies run in a separate environment, never in the ROS 2 / app Python. No vision output reaches robot motion; V2–V5 need separate approval. See `docs/VISION.md`.

## Brand Commitments

Name: **KR810 Control**. No logo or brand identity beyond that. The existing dark industrial theme (`kr810_gui/ui/theme.py`) is the incumbent visual implementation, not a brand commitment.

## Evidence on Hand

- Offline pure test suite (`bash scripts/check_project.sh`; 118 tests per `docs/ROADMAP.md`).
- Telemetry analysis tooling: `scripts/analyze_telemetry.py`, `scripts/offline_experiment.py`.
- No physical-robot measurement results are recorded in the repo yet. Do not invent cycle times, accuracy figures, or reliability numbers.

## Product Principles

1. **State before action.** The operator must always be able to see the cell state, the active gate, and what the next command will do before they press anything.
2. **Never overstate safety.** Labels, colors, and copy must not make a software gate look like a safety device, or a service response look like a confirmed arrival.
3. **Explicit intent for motion.** Anything that can move hardware takes a deliberate, confirmed action; safe options are the defaults.
4. **Real and simulated stay visibly distinct.** Offline mode and its data are never mistaken for the real cell.
5. **Measurement integrity.** The thesis depends on telemetry the operator can trust; the UI observes and never alters it.
