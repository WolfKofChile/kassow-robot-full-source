"""Offline analysis of recorded cycle telemetry (pure Python, stdlib only).

Metrics
-------
* **Cycle time** ``T_cycle``: cycle_start -> cycle_end, plus per-step durations.
* **Reliability**: share of completed cycles, failures grouped by step.
* **Positioning at the stations** (ISO 9283:1998 §7.2 / §7.6 formulas), from
  the TCP pose measured right after each confirmed MoveLinear arrival at A/B:

  - pose accuracy  ``AP_P = sqrt((x̄-x_c)² + (ȳ-y_c)² + (z̄-z_c)²)``
  - pose repeatability ``RP_l = l̄ + 3·S_l`` with
    ``l_j = |p_j - p̄|``, ``l̄ = mean(l_j)``, ``S_l = sqrt(Σ(l_j-l̄)²/(n-1))``
  - orientation per axis: ``AP_a = ā - a_c`` and ``RP_a = ±3·S_a``

  Limitation: the pose comes from the robot controller's own feedback
  (``/kr/system/state`` TCP), not from external metrology as ISO 9283
  prescribes. The result is the *controller-reported* repeatability; state it
  as such in the thesis. ISO 9283 recommends n = 30 cycles.
* **Latency** (software side): trigger received -> first motion command,
  robot task end -> completion published, trigger -> completion.
"""

import csv
import json
import math
import re
from pathlib import Path

STATION_PATTERN = re.compile(r"DESCEND\s+([AB])\b")


# ----------------------------------------------------------------------
# Loading
# ----------------------------------------------------------------------
def load_cycle(path):
    """Parse one cycle file. Corrupt/partial lines are skipped."""
    cycle = {"path": str(path), "meta": {}, "events": [], "samples": [], "end": None}
    try:
        lines = Path(path).read_text(encoding="utf-8").splitlines()
    except OSError:
        return cycle
    for line in lines:
        try:
            record = json.loads(line)
        except (json.JSONDecodeError, ValueError):
            continue
        if not isinstance(record, dict):
            continue
        kind = record.get("kind")
        if kind == "cycle_start":
            cycle["meta"] = record
        elif kind == "cycle_end":
            cycle["end"] = record
        elif kind == "sample":
            cycle["samples"].append(record)
        else:
            cycle["events"].append(record)
    return cycle


def cycle_files(directory):
    root = Path(directory).expanduser()
    if not root.is_dir():
        return []
    return sorted(root.glob("*/*.jsonl"))


def load_cycles(directory, *, backend=None, include_incomplete=False):
    cycles = []
    for path in cycle_files(directory):
        cycle = load_cycle(path)
        if not cycle["meta"]:
            continue
        if cycle["end"] is None and not include_incomplete:
            continue
        if backend is not None and str(cycle["meta"].get("backend", "")) != backend:
            continue
        cycles.append(cycle)
    cycles.sort(key=lambda c: c["meta"].get("t", 0.0))
    return cycles


# ----------------------------------------------------------------------
# Statistics
# ----------------------------------------------------------------------
def stats(values):
    data = sorted(float(v) for v in values if v is not None and math.isfinite(float(v)))
    n = len(data)
    if n == 0:
        return {"n": 0, "mean": None, "std": None, "min": None, "max": None, "median": None, "p95": None}
    mean = sum(data) / n
    std = math.sqrt(sum((v - mean) ** 2 for v in data) / (n - 1)) if n > 1 else 0.0

    def quantile(q):
        position = (n - 1) * q
        low = math.floor(position)
        high = math.ceil(position)
        return data[low] + (data[high] - data[low]) * (position - low)

    return {
        "n": n,
        "mean": mean,
        "std": std,
        "min": data[0],
        "max": data[-1],
        "median": quantile(0.5),
        "p95": quantile(0.95),
    }


def _wrap(value):
    return (float(value) + 180.0) % 360.0 - 180.0


def iso9283_position(measured, commanded):
    """Pose accuracy AP_P and repeatability RP_l (mm) for one station."""
    points = [tuple(float(v) for v in p[:3]) for p in measured if p is not None and len(p) >= 3]
    n = len(points)
    if n == 0:
        return {"n": 0}
    mean = tuple(sum(p[i] for p in points) / n for i in range(3))
    c = tuple(float(v) for v in commanded[:3])
    ap = math.sqrt(sum((mean[i] - c[i]) ** 2 for i in range(3)))
    distances = [math.sqrt(sum((p[i] - mean[i]) ** 2 for i in range(3))) for p in points]
    l_bar = sum(distances) / n
    s_l = math.sqrt(sum((d - l_bar) ** 2 for d in distances) / (n - 1)) if n > 1 else None
    return {
        "n": n,
        "mean": list(mean),
        "commanded": list(c),
        "AP_mm": ap,
        "AP_axes_mm": [mean[i] - c[i] for i in range(3)],
        "l_bar_mm": l_bar,
        "S_l_mm": s_l,
        "RP_mm": (l_bar + 3.0 * s_l) if s_l is not None else None,
    }


def iso9283_orientation(measured, commanded):
    """Per-axis orientation accuracy AP_a and repeatability ±3·S_a (deg)."""
    rots = [tuple(float(v) for v in r[:3]) for r in measured if r is not None and len(r) >= 3]
    n = len(rots)
    if n == 0:
        return {"n": 0}
    c = tuple(float(v) for v in commanded[:3])
    # Deviations relative to the command, wrapped so 179.9 vs -179.9 is 0.2.
    deviations = [[_wrap(r[i] - c[i]) for i in range(3)] for r in rots]
    mean_dev = [sum(d[i] for d in deviations) / n for i in range(3)]
    std = [
        math.sqrt(sum((d[i] - mean_dev[i]) ** 2 for d in deviations) / (n - 1)) if n > 1 else None
        for i in range(3)
    ]
    return {
        "n": n,
        "AP_deg": mean_dev,
        "S_deg": std,
        "RP_deg": [3.0 * s if s is not None else None for s in std],
    }


# ----------------------------------------------------------------------
# Per-cycle summary
# ----------------------------------------------------------------------
def cycle_summary(cycle):
    meta = cycle["meta"]
    end = cycle["end"] or {}
    events = cycle["events"]
    steps = [e for e in events if e.get("kind") == "step"]
    motions = [e for e in events if e.get("kind") == "motion"]
    mqtt = {e.get("event"): e for e in events if e.get("kind") == "mqtt"}
    end_dt = end.get("duration_s")

    step_durations = {}
    for index, step in enumerate(steps):
        stop = steps[index + 1]["dt"] if index + 1 < len(steps) else end_dt
        if stop is not None:
            step_durations[step.get("step", f"step{index}")] = float(stop) - float(step["dt"])

    stations = []
    for motion in motions:
        match = STATION_PATTERN.search(str(motion.get("name", "")))
        if motion.get("type") == "linear" and match and motion.get("ok"):
            stations.append(
                {
                    "station": match.group(1),
                    "target_p": motion.get("target_p"),
                    "target_r": motion.get("target_r"),
                    "measured_p": motion.get("measured_p"),
                    "measured_r": motion.get("measured_r"),
                    "error_p_mm": motion.get("error_p_mm"),
                }
            )

    timestamps = dict(meta.get("mqtt_timestamps") or {})
    if "done_published" in mqtt:
        timestamps["done_published"] = mqtt["done_published"].get("t")
    first_command = None
    if motions:
        first = motions[0]
        first_command = float(first["t"]) - float(first.get("duration_s") or 0.0)
    last_motion_end = float(motions[-1]["t"]) if motions else None
    trigger = timestamps.get("trigger_received")
    done = timestamps.get("done_published")

    def diff(a, b):
        return (float(a) - float(b)) if a is not None and b is not None else None

    return {
        "cycle_id": meta.get("cycle", ""),
        "start_time": meta.get("t"),
        "backend": meta.get("backend", ""),
        "direction": meta.get("direction", ""),
        "mode": meta.get("mode", ""),
        "job_id": meta.get("job_id", ""),
        "joint_speed": meta.get("joint_speed"),
        "linear_speed": meta.get("linear_speed"),
        "status": end.get("status", "incomplete"),
        "failed_step": end.get("step", "") if end.get("status") not in (None, "completed") else "",
        "reason": end.get("reason", ""),
        "duration_s": end_dt,
        "step_durations": step_durations,
        "motion_count": len(motions),
        "stations": stations,
        "trigger_to_first_motion_s": diff(first_command, trigger),
        "task_end_to_done_s": diff(done, last_motion_end),
        "trigger_to_done_s": diff(done, trigger),
        "samples": len(cycle["samples"]),
    }


# ----------------------------------------------------------------------
# Aggregate
# ----------------------------------------------------------------------
def summarize(cycles):
    rows = [cycle_summary(c) for c in cycles]
    completed = [r for r in rows if r["status"] == "completed"]
    failures = {}
    for row in rows:
        if row["status"] != "completed":
            key = row["failed_step"] or row["status"]
            failures[key] = failures.get(key, 0) + 1

    by_direction = {}
    for direction in sorted({r["direction"] for r in completed}):
        subset = [r for r in completed if r["direction"] == direction]
        by_direction[direction] = stats(r["duration_s"] for r in subset)

    step_names = []
    for row in completed:
        for name in row["step_durations"]:
            if name not in step_names:
                step_names.append(name)
    steps = {
        name: stats(r["step_durations"].get(name) for r in completed if name in r["step_durations"])
        for name in step_names
    }

    stations = {}
    for label in ("A", "B"):
        samples = [s for r in completed for s in r["stations"] if s["station"] == label]
        if not samples:
            continue
        commanded_p = samples[0]["target_p"]
        commanded_r = samples[0]["target_r"]
        consistent = all(s["target_p"] == commanded_p for s in samples)
        stations[label] = {
            "position": iso9283_position([s["measured_p"] for s in samples], commanded_p),
            "orientation": iso9283_orientation([s["measured_r"] for s in samples], commanded_r),
            "consistent_target": consistent,
        }

    latency = {
        "trigger_to_first_motion_s": stats(r["trigger_to_first_motion_s"] for r in rows),
        "task_end_to_done_s": stats(r["task_end_to_done_s"] for r in rows),
        "trigger_to_done_s": stats(r["trigger_to_done_s"] for r in completed),
    }

    total = len(rows)
    return {
        "cycles": total,
        "completed": len(completed),
        "success_rate": (len(completed) / total) if total else None,
        "failures_by_step": failures,
        "cycle_time_by_direction": by_direction,
        "cycle_time_all": stats(r["duration_s"] for r in completed),
        "step_durations": steps,
        "stations": stations,
        "latency": latency,
        "backends": sorted({r["backend"] for r in rows}),
        "rows": rows,
    }


# ----------------------------------------------------------------------
# Output
# ----------------------------------------------------------------------
def _fmt(value, digits=3):
    if value is None:
        return "—"
    if isinstance(value, (list, tuple)):
        return "(" + ", ".join(_fmt(v, digits) for v in value) + ")"
    return f"{float(value):.{digits}f}"


def to_markdown(summary):
    lines = ["# KR810 cycle telemetry report", ""]
    rate = summary["success_rate"]
    lines += [
        f"- Cycles analysed: **{summary['cycles']}** (completed {summary['completed']}, "
        f"success rate {_fmt(rate * 100 if rate is not None else None, 1)} %)",
        f"- Backends: {', '.join(summary['backends']) or '—'}",
        "",
        "## Cycle time (completed cycles, s)",
        "",
        "| Direction | n | mean | std | min | median | p95 | max |",
        "|---|---|---|---|---|---|---|---|",
    ]
    rows = dict(summary["cycle_time_by_direction"])
    rows["all"] = summary["cycle_time_all"]
    for name, s in rows.items():
        lines.append(
            f"| {name} | {s['n']} | {_fmt(s['mean'])} | {_fmt(s['std'])} | {_fmt(s['min'])} | "
            f"{_fmt(s['median'])} | {_fmt(s['p95'])} | {_fmt(s['max'])} |"
        )
    lines += ["", "## Step durations (s)", "", "| Step | n | mean | std | max |", "|---|---|---|---|---|"]
    for name, s in summary["step_durations"].items():
        lines.append(f"| {name} | {s['n']} | {_fmt(s['mean'])} | {_fmt(s['std'])} | {_fmt(s['max'])} |")
    lines += [
        "",
        "## Station positioning (ISO 9283 formulas, controller-reported TCP)",
        "",
        "| Station | n | AP (mm) | RP (mm) | AP axes x,y,z (mm) | AP orient. (deg) | RP orient. ±(deg) |",
        "|---|---|---|---|---|---|---|",
    ]
    for label, data in summary["stations"].items():
        p, o = data["position"], data["orientation"]
        lines.append(
            f"| {label} | {p.get('n', 0)} | {_fmt(p.get('AP_mm'))} | {_fmt(p.get('RP_mm'))} | "
            f"{_fmt(p.get('AP_axes_mm'))} | {_fmt(o.get('AP_deg'))} | {_fmt(o.get('RP_deg'))} |"
        )
    if not summary["stations"]:
        lines.append("| — | 0 | — | — | — | — | — |")
    lines += ["", "## Latency (s, software side)", "", "| Interval | n | mean | std | max |", "|---|---|---|---|---|"]
    for name, s in summary["latency"].items():
        lines.append(f"| {name} | {s['n']} | {_fmt(s['mean'])} | {_fmt(s['std'])} | {_fmt(s['max'])} |")
    lines += ["", "## Failures by step", ""]
    if summary["failures_by_step"]:
        for step, count in sorted(summary["failures_by_step"].items(), key=lambda kv: -kv[1]):
            lines.append(f"- {step}: {count}")
    else:
        lines.append("- none")
    lines += [
        "",
        "> Positioning uses the TCP reported by the robot controller after each confirmed",
        "> MoveLinear arrival, not external metrology. ISO 9283 recommends 30 cycles per test.",
        "",
    ]
    return "\n".join(lines)


CSV_FIELDS = (
    "cycle_id", "start_time", "backend", "direction", "mode", "job_id", "status",
    "failed_step", "reason", "duration_s", "joint_speed", "linear_speed", "motion_count",
    "trigger_to_first_motion_s", "task_end_to_done_s", "trigger_to_done_s",
)


def write_csv(summary, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS, extrasaction="ignore")
        writer.writeheader()
        for row in summary["rows"]:
            writer.writerow(row)
    return path


def write_station_csv(summary, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["cycle_id", "station", "x", "y", "z", "rx", "ry", "rz", "error_mm"])
        for row in summary["rows"]:
            for s in row["stations"]:
                p = s.get("measured_p") or [None] * 3
                r = s.get("measured_r") or [None] * 3
                writer.writerow([row["cycle_id"], s["station"], *p, *r, s.get("error_p_mm")])
    return path


def recent_cycles(directory, limit=50):
    """Newest-first light summaries for the GUI history view."""
    rows = []
    for path in reversed(cycle_files(directory)):
        cycle = load_cycle(path)
        if not cycle["meta"]:
            continue
        summary = cycle_summary(cycle)
        summary.pop("stations", None)
        rows.append(summary)
        if len(rows) >= int(limit):
            break
    return rows
