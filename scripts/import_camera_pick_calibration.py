#!/usr/bin/env python3
"""Install a camera-pick calibration as runtime data (validated first).

    python3 scripts/import_camera_pick_calibration.py SRC.json --background PHOTO.jpg
    python3 scripts/import_camera_pick_calibration.py SRC.json --background PHOTO.jpg --dest PATH --force

PHOTO is a photo taken at the capture pose with the same camera (e.g. the
camera app's raw_*.jpg): the background gate compares the fixed machinery in
its top rows (--rows, default 0 105) with every capture-pose measurement.
It is copied next to the calibration as camera_pick_background<ext>.

Default destination: KR810_CAMERA_PICK_CALIBRATION (~/.config/kr810_control/camera_pick.json).
An existing calibration is only replaced with --force, after a timestamped backup.
Never touches the robot.
"""

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from kr810_gui.camera_pick.calibration import CalibrationError, load_calibration  # noqa: E402
from kr810_gui.camera_pick.storage import install_calibration  # noqa: E402
from kr810_gui.settings.camera_pick import CAMERA_PICK_CALIBRATION_PATH  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source")
    ap.add_argument("--background", help="photo at the capture pose (fixed-background reference)")
    ap.add_argument("--rows", type=int, nargs=2, metavar=("FIRST", "LAST"), help="background strip rows (default 0 105)")
    ap.add_argument("--dest", default=str(CAMERA_PICK_CALIBRATION_PATH))
    ap.add_argument("--force", action="store_true", help="replace an existing calibration (backup kept)")
    a = ap.parse_args(argv)
    src, dest = Path(a.source), Path(a.dest).expanduser()
    try:
        data = json.loads(src.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        print(f"refused: cannot read {src}: {exc}", file=sys.stderr)
        return 2

    photo = None
    if a.background:
        photo = Path(a.background).expanduser()
        if not photo.is_file():
            print(f"refused: background photo {photo} not found", file=sys.stderr)
            return 2
        rows = list(a.rows) if a.rows else list((data.get("background") or {}).get("rows", [0, 105]))
        data["background"] = {"rows": rows}
    elif isinstance(data.get("background"), dict) and data["background"].get("image"):
        old = Path(data["background"]["image"]).expanduser()
        photo = old if old.is_absolute() else src.resolve().parent / old
        data["background"] = {"rows": list(data["background"].get("rows", [0, 105]))}
    else:
        print("refused: no background reference; give --background PHOTO taken at the capture pose", file=sys.stderr)
        return 2

    try:
        install_calibration(data, dest, photo, force=a.force)
    except FileExistsError as exc:
        print(f"refused: {exc} (use --force)", file=sys.stderr)
        return 1
    except CalibrationError as exc:
        print(f"refused: {exc}", file=sys.stderr)
        return 2
    cal = load_calibration(dest)
    print(f"installed {dest} (created {cal.created or '?'}, capture {cal.capture_tcp.tolist()}, "
          f"limits X {cal.limits_x} Y {cal.limits_y}, background {cal.background_image.name})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
