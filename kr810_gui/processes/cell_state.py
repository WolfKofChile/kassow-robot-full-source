"""What the application remembers about the cell between runs: tray slots and a possibly held item.

Memory only: nothing here is measured. A file that cannot be read or written
blocks every run (a lost "may be holding" note could drop an item).
"""

import threading
import time

from .files import DataFileError, read_json, write_json
from .tray import EMPTY, FULL, UNKNOWN

STATES = (EMPTY, FULL, UNKNOWN)


class CellState:
    def __init__(self, path):
        self.path = path
        self._lock = threading.RLock()
        self._slots = {}
        self._holding = None        # {"since": wall time, "by": text} or None
        self.error = ""
        try:
            self._slots, self._holding = self._clean(read_json(path))
        except DataFileError as exc:
            self.error = str(exc)

    @staticmethod
    def _clean(data):
        if data is None:
            return {}, None
        slots = data.get("slots", {}) if isinstance(data, dict) else None
        if not isinstance(slots, dict) or any(v not in STATES for v in slots.values()):
            raise DataFileError("cell_state.json: trạng thái ô khay không hợp lệ")
        if "holding" not in data:
            raise DataFileError("cell_state.json thiếu ghi nhận cầm vật")
        holding = data["holding"]
        if holding is not None and not isinstance(holding, dict):
            raise DataFileError("cell_state.json: ghi nhận cầm vật không hợp lệ")
        return dict(slots), holding

    def _write(self, slots, holding):
        """Persist first, then remember; returns "" or the reason it was not possible."""
        if self.error:
            return self.error
        try:
            write_json(self.path, {"slots": slots, "holding": holding})
        except (OSError, ValueError) as exc:
            return f"không ghi được {self.path}: {exc}"
        self._slots, self._holding = slots, holding
        return ""

    def check_writable(self):
        """"" when the file can be written right now (the run gate), else the reason."""
        with self._lock:
            return self._write(dict(self._slots), self._holding)

    # ------------------------------------------------------------------
    def slots(self):
        with self._lock:
            return dict(self._slots)

    def set_slot(self, name, state):
        if state not in STATES:
            return f"trạng thái ô khay không hợp lệ: {state}"
        with self._lock:
            return self._write({**self._slots, str(name): state}, self._holding)

    def forget_slot(self, name):
        with self._lock:
            return self._write({k: v for k, v in self._slots.items() if k != name}, self._holding)

    # ------------------------------------------------------------------
    @property
    def holding(self):
        with self._lock:
            return None if self._holding is None else dict(self._holding)

    def set_holding(self, by):
        """Called before a close command: the gripper may hold an item from now on."""
        with self._lock:
            return self._write(dict(self._slots), {"since": time.time(), "by": str(by)})

    def clear_holding(self):
        with self._lock:
            if self._holding is None and not self.error:
                return ""
            return self._write(dict(self._slots), None)
