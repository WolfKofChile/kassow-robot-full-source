#!/usr/bin/env python3
"""Run N pick/place cycles on the OFFLINE simulated cell and analyse them.

Validates the complete measurement chain (application core -> telemetry ->
analysis) without any hardware, e.g. before the physical experiments:

    python3 scripts/offline_experiment.py --cycles 30 --mode mqtt --out /tmp/kr810_offline

No robot, ROS, KORD or broker is used. Data goes to a sandbox (default:
<out>/sandbox), never to ~/.config or the real telemetry directory.
Results describe the SIMULATION, not the robot.
"""

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cycles", type=int, default=10)
    parser.add_argument("--mode", choices=("manual", "mqtt"), default="manual")
    parser.add_argument("--direction", choices=("alternate", "A_TO_B", "B_TO_A"), default="alternate")
    parser.add_argument("--time-scale", type=float, default=10.0)
    parser.add_argument("--tcp-noise-mm", type=float, default=0.05)
    parser.add_argument("--trigger-delay", type=float, default=0.2)
    parser.add_argument("--out", default="kr810_offline_experiment")
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args(argv)

    out = Path(args.out).expanduser().resolve()
    from kr810_gui.offline.sandbox import configure_sandbox, demo_task_kwargs

    sandbox = configure_sandbox(out / "sandbox")

    from kr810_gui.offline.backend import OfflineBackend
    from kr810_gui.telemetry.analysis import load_cycles, summarize, to_markdown, write_csv, write_station_csv

    backend = OfflineBackend(
        time_scale=args.time_scale,
        tcp_noise_mm=args.tcp_noise_mm,
        auto_trigger_delay_sec=args.trigger_delay if args.mode == "mqtt" else None,
        seed=args.seed,
    )

    class Signal:
        def __init__(self, sink=None):
            self.sink = sink

        def emit(self, value):
            if self.sink:
                self.sink(value)

    class Console:
        log_signal = Signal(lambda text: None)
        status_signal = Signal()
        completed_signal = Signal()
        joint_update_signal = Signal()
        remote_command_signal = Signal()

        def get_speed(self):
            return 20.0

    backend.set_gui(Console())
    deadline = time.monotonic() + 5
    while not backend.kord_feedback_live() and time.monotonic() < deadline:
        time.sleep(0.05)
    backend.set_app_enabled(True)
    kwargs = demo_task_kwargs()

    for index in range(args.cycles):
        direction = (
            ("A_TO_B" if index % 2 == 0 else "B_TO_A") if args.direction == "alternate" else args.direction
        )
        if args.mode == "manual":
            started = backend.run_phase1_pick_place(**kwargs, direction=direction)
        else:
            process = "export" if direction == "A_TO_B" else "import"
            started = backend.start_mqtt_pick_place_process(process, **kwargs)
        if not started:
            print(f"cycle {index + 1}: not started", file=sys.stderr)
            backend.reset_task()
            continue
        time.sleep(0.05)
        while backend.mqtt_workflow.is_active() or backend._task_thread_active():
            time.sleep(0.02)
        state = backend._process_snapshot()["process_state"]
        print(f"cycle {index + 1}/{args.cycles} {direction}: {state}", file=sys.stderr)
        if state != "DONE":
            backend.reset_task()

    backend.telemetry.flush()
    backend.shutdown()

    telemetry_dir = sandbox / "telemetry"
    summary = summarize(load_cycles(telemetry_dir))
    report = "> OFFLINE SIMULATION RESULTS — not robot measurements.\n\n" + to_markdown(summary)
    out.mkdir(parents=True, exist_ok=True)
    (out / "report.md").write_text(report, encoding="utf-8")
    write_csv(summary, out / "cycles.csv")
    write_station_csv(summary, out / "stations.csv")
    print(report)
    print(f"\nWritten to {out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
