"""The tray shared by every list: taught slots K1, K2, ... and the choice of slots for a run."""

from ..runtime.validation import validate_vertical_pair
from .files import DataFileError, read_json, write_json
from .model import step_title
from .poses import clean_pose

EMPTY, FULL, UNKNOWN = "empty", "full", "unknown"


class Tray:
    """``slots``: ``{"K1": {"grip": pose, "above": pose}}`` in teaching order."""

    def __init__(self, path):
        self.path = path
        self.slots = {}
        self.error = ""
        self.reload()

    def reload(self):
        self.slots, self.error = {}, ""
        try:
            self.slots = self._clean(read_json(self.path))
        except DataFileError as exc:
            self.error = str(exc)

    @staticmethod
    def _clean(data):
        if data is None:
            return {}
        slots = data.get("slots") if isinstance(data, dict) else None
        if not isinstance(slots, dict):
            raise DataFileError("tray.json không có danh sách ô khay")
        return {str(name): Tray.clean_slot(name, slot) for name, slot in slots.items()}

    @staticmethod
    def clean_slot(name, slot):
        slot = slot if isinstance(slot, dict) else {}
        grip, above = clean_pose(slot.get("grip"), name), clean_pose(slot.get("above"), f"trên {name}")
        ok, detail = validate_vertical_pair(name, grip["tcp"], f"trên {name}", above["tcp"])
        if not ok:
            raise DataFileError(f"ô {name}: {detail}")
        return {"grip": grip, "above": above}

    def next_name(self):
        n = 1
        while f"K{n}" in self.slots:
            n += 1
        return f"K{n}"

    def _write(self, slots):
        if self.error:
            raise DataFileError(self.error)     # never overwrite a file that could not be read
        write_json(self.path, {"slots": slots})
        self.slots = slots

    def set_slot(self, name, grip, above):
        slot = self.clean_slot(name, {"grip": grip, "above": above})
        self._write({**self.slots, str(name): slot})

    def delete_slot(self, name):
        self._write({key: slot for key, slot in self.slots.items() if key != name})


def choose_slots(steps, names, states):
    """Slots for the tray steps of one run: ``({step index: slot name}, "")`` or ``(None, reason)``.

    ``steps`` is the full step list; "Đặt" takes the first empty slot, "Lấy" the
    first full one. A slot of unknown state is never used.
    """
    chosen = {}
    for index, step in enumerate(steps, 1):
        if step["type"] not in ("tray_take", "tray_place"):
            continue
        wanted = EMPTY if step["type"] == "tray_place" else FULL
        name = next((n for n in names if states.get(n, UNKNOWN) == wanted and n not in chosen.values()), None)
        if name is None:
            text = "ô khay trống" if wanted == EMPTY else "ô khay có hàng"
            unknown = [n for n in names if states.get(n, UNKNOWN) == UNKNOWN]
            hint = f" (ô {', '.join(unknown)} chưa rõ: bấm vào ô để sửa)" if unknown else ""
            return None, f"{step_title(step)}: không còn {text}{hint}"
        chosen[index] = name
    return chosen, ""
