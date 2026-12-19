#!/usr/bin/env python3
"""Validate the nominal KR810 model against recorded telemetry (S2).

    python3 scripts/validate_kinematics.py PATH [PATH ...]
    python3 scripts/validate_kinematics.py ~/kr810_samples/ --fit-base-offset

PATH is a telemetry cycle file (*.jsonl), a telemetry directory
(<dir>/<day>/<cycle>.jsonl) or a pose-capture directory written by the
"Ghi tư thế" button in the Kinematics tab (same layout). There is deliberately
no default location: the operator chooses which recordings are read. Only
taught points, captured poses and stationary samples from real-robot
recordings are used; offline-simulation recordings are skipped.

Read-only: never connects to the robot, ROS, KORD or a broker; writes nothing.
Exit code: 0 = PASS, 1 = FAIL or insufficient data, 2 = input error.
"""

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from kr810_gui.kinematics import load_kr810_chain  # noqa: E402
from kr810_gui.kinematics.validation import (  # noqa: E402
    DEFAULT_GATE_MM,
    load_telemetry_poses,
    validate_model,
)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="+", help="telemetry / pose-capture files or directories")
    parser.add_argument("--gate-mm", type=float, default=DEFAULT_GATE_MM, help="max position residual to pass")
    parser.add_argument("--fit-base-offset", action="store_true", help="also fit a base-frame translation")
    parser.add_argument("--stationary-deg", type=float, default=0.05, help="max joint change between samples at rest")
    parser.add_argument("--model", default=None, help="robot description (default: checked-in KR810 model)")
    args = parser.parse_args(argv)
    try:
        poses = load_telemetry_poses(args.paths, stationary_deg=args.stationary_deg)
        chain = load_kr810_chain(args.model)
    except (OSError, ValueError) as exc:
        print(f"input error: {exc}")
        return 2
    report = validate_model(chain, poses, gate_mm=args.gate_mm, fit_base_offset=args.fit_base_offset)
    print(report.summary())
    sources = {}
    for pose in poses:
        sources[pose.source] = sources.get(pose.source, 0) + 1
    print("  poses used            : " + (", ".join(f"{k} x{v}" for k, v in sorted(sources.items())) or "none"))
    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
