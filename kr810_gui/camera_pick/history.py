"""History of a camera-pick calibration, read from its backups (spec 2026-12-16 §5.5). Read only.

Every save backs up the previous JSON and the previous background photo with the same stamp
(``storage._backup``), and "confirm verified" backs up only the JSON. So:

* one calibration = one ``created`` value; its last JSON (the live file or the newest backup holding it)
  gives the verified flag;
* its background photo = the photo backup carrying the stamp of a JSON backup that holds it (the save that
  replaced it), or the live photo for the live calibration.
"""

import json
import re
from pathlib import Path

_STAMP = re.compile(r"\.bak-(\d{8}_\d{6}(?:-\d+)?)$")


def _stamp(path):
    m = _STAMP.search(path.name)
    return m.group(1) if m else None


def _read(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def _row(data, background, source):
    wizard = data.get("wizard") or {}
    return {
        "created": str(data.get("created", "?")),
        "reference_pixel": data.get("reference_pixel"),
        "px_per_mm": data.get("px_per_mm_robot_move"),
        "mm_per_px": data.get("mm_per_px"),
        "residual_px": wizard.get("scale_residual_px"),
        "verified": bool(data.get("verified", False)),
        "capture_tcp": (data.get("capture_pose") or {}).get("tcp_mm"),
        "pick_tcp": (data.get("pick_pose") or {}).get("tcp_mm"),
        "background": str(background) if background else None,
        "rows": list((data.get("background") or {}).get("rows", [0, 105])),
        "source": str(source),
        "current": False,
    }


def calibration_history(path):
    """Rows, oldest first; the last one has ``current`` = True when the live file is readable."""
    path = Path(path).expanduser()
    folder = path.parent
    if not folder.is_dir():
        return []
    backups = sorted((p for p in folder.glob(f"{path.name}.bak-*") if _stamp(p)), key=lambda p: _stamp(p))
    rows, index = [], {}

    def add(data, background, source):
        row = _row(data, background, source)
        key = row["created"]
        if key in index:
            old = rows[index[key]]
            old.update(verified=row["verified"], source=row["source"])   # newest state of that calibration
            if row["background"] and not old["background"]:
                old["background"] = row["background"]
        else:
            index[key] = len(rows)
            rows.append(row)
        return rows[index[key]]

    for bak in backups:
        data = _read(bak)
        if data is None:
            continue
        name = (data.get("background") or {}).get("image")
        photo = folder / f"{name}.bak-{_stamp(bak)}" if name else None
        add(data, photo if photo is not None and photo.is_file() else None, bak)
    live = _read(path) if path.is_file() else None
    if live is not None:
        name = (live.get("background") or {}).get("image")
        photo = folder / name if name else None
        row = add(live, None, path)
        row["background"] = str(photo) if photo is not None and photo.is_file() else row["background"]
        row["current"] = True
        rows.append(rows.pop(index[row["created"]]))           # the live calibration is always last
    return rows
