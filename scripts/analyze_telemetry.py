#!/usr/bin/env python3
"""Analyse recorded KR810 cycle telemetry.

    python3 scripts/analyze_telemetry.py                       # default telemetry dir
    python3 scripts/analyze_telemetry.py DIR --backend "ROS 2" # real robot only
    python3 scripts/analyze_telemetry.py DIR --out results/    # + report.md, CSVs
    python3 scripts/analyze_telemetry.py DIR --out results/ --plots   # needs matplotlib

Read-only: never connects to the robot, ROS or a broker.
"""

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from kr810_gui.telemetry.analysis import (  # noqa: E402
    load_cycles,
    summarize,
    to_markdown,
    write_csv,
    write_station_csv,
)


def default_directory():
    from kr810_gui.settings.runtime import TELEMETRY_DIR

    return TELEMETRY_DIR


def plot(summary, out):
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skipping plots", file=sys.stderr)
        return []
    files = []
    rows = [r for r in summary["rows"] if r["status"] == "completed" and r["duration_s"] is not None]
    if rows:
        fig, ax = plt.subplots(figsize=(7, 4))
        for direction in sorted({r["direction"] for r in rows}):
            values = [r["duration_s"] for r in rows if r["direction"] == direction]
            ax.plot(range(1, len(values) + 1), values, marker="o", label=direction)
        ax.set_xlabel("Cycle #")
        ax.set_ylabel("Cycle time (s)")
        ax.set_title("KR810 cycle time")
        ax.grid(alpha=0.3)
        ax.legend()
        path = out / "cycle_time.png"
        fig.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)
        files.append(path)
    for label in sorted({s["station"] for r in rows for s in r["stations"]}):
        points = [s["measured_p"] for r in rows for s in r["stations"] if s["station"] == label and s["measured_p"]]
        target = next(s["target_p"] for r in rows for s in r["stations"] if s["station"] == label)
        if not points:
            continue
        fig, ax = plt.subplots(figsize=(5, 5))
        ax.scatter([p[0] - target[0] for p in points], [p[1] - target[1] for p in points], s=14)
        ax.axhline(0, color="grey", lw=0.8)
        ax.axvline(0, color="grey", lw=0.8)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("ΔX (mm)")
        ax.set_ylabel("ΔY (mm)")
        ax.set_title(f"Station {label}: arrival deviation (n={len(points)})")
        ax.grid(alpha=0.3)
        path = out / f"station_{label}_xy.png"
        fig.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)
        files.append(path)
    return files


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("directory", nargs="?", default=None, help="telemetry directory")
    parser.add_argument("--backend", default=None, help='only cycles from this backend, e.g. "ROS 2"')
    parser.add_argument("--out", default=None, help="write report.md, cycles.csv, stations.csv here")
    parser.add_argument("--plots", action="store_true", help="also write PNG plots (matplotlib)")
    args = parser.parse_args(argv)

    directory = Path(args.directory).expanduser() if args.directory else default_directory()
    cycles = load_cycles(directory, backend=args.backend)
    if not cycles:
        print(f"No completed cycle files found in {directory}", file=sys.stderr)
        return 1
    summary = summarize(cycles)
    report = to_markdown(summary)
    print(report)
    if args.out:
        out = Path(args.out).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        (out / "report.md").write_text(report, encoding="utf-8")
        write_csv(summary, out / "cycles.csv")
        write_station_csv(summary, out / "stations.csv")
        written = ["report.md", "cycles.csv", "stations.csv"]
        if args.plots:
            written += [p.name for p in plot(summary, out)]
        print(f"\nWritten to {out}: {', '.join(written)}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
