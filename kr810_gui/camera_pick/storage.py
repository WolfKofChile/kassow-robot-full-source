"""Write camera-pick calibrations: validated first, previous file always backed up.

Used by the in-app wizard (Save / confirm verified) and by
scripts/import_camera_pick_calibration.py. Standard library only.
"""

import json
import shutil
import tempfile
from datetime import datetime
from pathlib import Path

from .calibration import CalibrationError, load_calibration

BACKGROUND_NAME = "camera_pick_background"
MOLD_BACKGROUND_NAME = "camera_pick_mold_background"


def _backup(path: Path) -> Path:
    stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
    backup = path.with_name(f"{path.name}.bak-{stamp}")
    n = 2
    while backup.exists():
        backup = path.with_name(f"{path.name}.bak-{stamp}-{n}")
        n += 1
    shutil.copy2(path, backup)
    return backup


def _write_json(path: Path, data: dict):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    tmp.replace(path)  # atomic on the same filesystem


def install_calibration(data: dict, dest, background_photo, *, force: bool, background_name=BACKGROUND_NAME) -> Path:
    """Validate ``data`` with the photo as background, back up ``dest`` and install both."""
    dest, photo = Path(dest).expanduser(), Path(background_photo).expanduser()
    if not photo.is_file():
        raise CalibrationError(f"background photo {photo} does not exist")
    data = json.loads(json.dumps(data))  # private copy
    rows = list((data.get("background") or {}).get("rows", [0, 105]))
    name = f"{background_name}{photo.suffix.lower() or '.jpg'}"
    data["background"] = {"image": name, "rows": rows}
    with tempfile.TemporaryDirectory() as tmp:
        trial = Path(tmp) / "camera_pick.json"
        trial.write_text(json.dumps(data), encoding="utf-8")
        shutil.copyfile(photo, Path(tmp) / name)
        load_calibration(trial)  # raises CalibrationError: nothing is written
    if dest.exists():
        if not force:
            raise FileExistsError(f"{dest} exists (replace it explicitly; a backup is kept)")
        _backup(dest)
        old_photo = dest.parent / name
        if old_photo.exists():
            _backup(old_photo)
    dest.parent.mkdir(parents=True, exist_ok=True)
    if photo.resolve() != (dest.parent / name).resolve():
        shutil.copyfile(photo, dest.parent / name)
    _write_json(dest, data)
    return dest


def install_calibrations(items, *, force: bool):
    """Install several calibrations or none: ``items`` = [(data, dest, background_photo, background_name)].

    Every calibration is validated before the first file is touched (spec 2026-12-16 §5.2).
    """
    for data, dest, photo, name in items:
        photo = Path(photo).expanduser()
        if not photo.is_file():
            raise CalibrationError(f"background photo {photo} does not exist")
        trial = json.loads(json.dumps(data))
        bg = f"{name}{photo.suffix.lower() or '.jpg'}"
        trial["background"] = {"image": bg, "rows": list((trial.get("background") or {}).get("rows", [0, 105]))}
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "camera_pick.json").write_text(json.dumps(trial), encoding="utf-8")
            shutil.copyfile(photo, Path(tmp) / bg)
            load_calibration(Path(tmp) / "camera_pick.json")
        if Path(dest).expanduser().exists() and not force:
            raise FileExistsError(f"{dest} exists (replace it explicitly; a backup is kept)")
    return [install_calibration(data, dest, photo, force=force, background_name=name)
            for data, dest, photo, name in items]


def set_field(path, key, value) -> None:
    """Back up ``path`` and rewrite only its field ``key``."""
    path = Path(path).expanduser()
    data = json.loads(path.read_text(encoding="utf-8"))
    _backup(path)
    data[key] = value
    _write_json(path, data)


def set_verified(path, value: bool) -> None:
    set_field(path, "verified", bool(value))
