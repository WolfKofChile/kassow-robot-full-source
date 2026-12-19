"""How the IMPORT grip differs from the EXPORT grip (spec 2026-12-16 §5.3): ``import_grip.json``.

    take_offset_mm               Z lấy = slot Z (taught with the export grip) + offset; positive = item hangs lower
    touch_z_mm / release_z_mm    absolute Z of the touch / release in the mold, taught with the tray grip
    drop_taught_with_offset_mm   offset in force when they were taught (another offset invalidates them)
    mold_grip_z_mm               Z gripped in the mold (mold calibration) when they were taught
"""

import math
from datetime import datetime

from ..settings.process import IMPORT_MOLD_Z_TOL_MM, TAKE_OFFSET_MAX_MM
from .files import DataFileError, read_json, write_json

KEYS = ("take_offset_mm", "taught_slot", "taught_at", "touch_z_mm", "release_z_mm", "drop_taught_with_offset_mm",
        "mold_grip_z_mm")


def _num(data, key):
    value = data.get(key)
    if value is None:
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise DataFileError(f"import_grip.json: {key} không phải số") from None
    if not math.isfinite(value):
        raise DataFileError(f"import_grip.json: {key} không hợp lệ")
    return value


class ImportGrip:
    def __init__(self, path):
        self.path = path
        self.data, self.error = {}, ""
        self.reload()

    def reload(self):
        self.data, self.error = {}, ""
        try:
            raw = read_json(self.path) or {}
            if not isinstance(raw, dict):
                raise DataFileError("import_grip.json không phải object")
            data = {k: raw.get(k) for k in KEYS if raw.get(k) is not None}
            for key in ("take_offset_mm", "touch_z_mm", "release_z_mm", "drop_taught_with_offset_mm",
                        "mold_grip_z_mm"):
                if key in data:
                    data[key] = _num(data, key)
            offset = data.get("take_offset_mm")
            if offset is not None and abs(offset) > TAKE_OFFSET_MAX_MM:
                raise DataFileError(f"import_grip.json: chênh lệch {offset:g} mm vượt ±{TAKE_OFFSET_MAX_MM:g} mm")
            self.data = data
        except DataFileError as exc:
            self.error = str(exc)

    @property
    def offset(self):
        return self.data.get("take_offset_mm")

    def _write(self, data):
        if self.error:
            raise DataFileError(self.error)     # never overwrite a file that could not be read
        write_json(self.path, data)
        self.data = data

    def set_offset(self, offset_mm, slot):
        offset = round(float(offset_mm), 2)
        if not abs(offset) <= TAKE_OFFSET_MAX_MM:
            raise DataFileError(f"chênh lệch {offset:g} mm vượt ±{TAKE_OFFSET_MAX_MM:g} mm")
        self._write({**self.data, "take_offset_mm": offset, "taught_slot": str(slot),
                     "taught_at": datetime.now().isoformat(timespec="seconds")})

    def set_touch(self, z_mm, mold_grip_z):
        data = dict(self.data, touch_z_mm=round(float(z_mm), 2), drop_taught_with_offset_mm=self.offset,
                    mold_grip_z_mm=round(float(mold_grip_z), 2))
        if self.data.get("drop_taught_with_offset_mm") != self.offset or \
                self.data.get("mold_grip_z_mm") != data["mold_grip_z_mm"]:
            data.pop("release_z_mm", None)      # taught for another grip or mold: not valid any more
        self._write(data)

    def set_release(self, z_mm):
        self._write(dict(self.data, release_z_mm=round(float(z_mm), 2)))

    def take_reason(self):
        """Why a tray take cannot use the tray grip, or ""."""
        if self.error:
            return self.error
        if self.offset is None:
            return "chưa dạy kiểu kẹp khay: tab Quy trình → ô khay → Dạy kiểu kẹp khay"
        return ""

    def touch_valid(self, mold_grip_z):
        d = self.data
        return (self.offset is not None and d.get("touch_z_mm") is not None
                and d.get("drop_taught_with_offset_mm") == self.offset
                and d.get("mold_grip_z_mm") is not None
                and abs(d["mold_grip_z_mm"] - float(mold_grip_z)) <= IMPORT_MOLD_Z_TOL_MM)

    def drop_reason(self, mold_grip_z):
        """Why an IMPORT release cannot use the taught release Z, or ""."""
        reason = self.take_reason()
        if reason:
            return reason
        d = self.data
        if d.get("release_z_mm") is None or d.get("touch_z_mm") is None:
            return "chưa dạy Z thả khi Nhập: tab Camera gắp → Khuôn → Độ cao thả khi Nhập"
        if d.get("drop_taught_with_offset_mm") != self.offset:
            return (f"Z thả được dạy với chênh lệch {d.get('drop_taught_with_offset_mm')} mm, chênh lệch hiện tại "
                    f"{self.offset:g} mm: dạy lại Z thả (tab Camera gắp → Khuôn)")
        if d.get("mold_grip_z_mm") is None or abs(d["mold_grip_z_mm"] - float(mold_grip_z)) > IMPORT_MOLD_Z_TOL_MM:
            return (f"hiệu chuẩn khuôn đổi Z kẹp ({d.get('mold_grip_z_mm')} → {float(mold_grip_z):.2f} mm): "
                    "dạy lại Z thả (tab Camera gắp → Khuôn)")
        return ""

    @property
    def release_z(self):
        return self.data.get("release_z_mm")

    @property
    def touch_z(self):
        return self.data.get("touch_z_mm")
