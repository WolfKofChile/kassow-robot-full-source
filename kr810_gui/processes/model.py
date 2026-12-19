"""Process lists: step types, the fixed steps of each kind, and the safety check of a list.

A list stores only the steps the operator may edit; ``full_steps`` adds the
fixed ones. "Holding an item" is derived from the step order, not a sensor.
"""

import copy
import math
from dataclasses import dataclass, field

from ..runtime.validation import validate_vertical_pair
from ..settings.process import LIFT_DEFAULT_MM, LIFT_STEP_MM, WAIT_STEP_SEC
from .files import DataFileError
from .poses import clean_pose

KINDS = {"export": "Xuất", "import": "Nhập", "normal": "Thường"}

TITLES = {
    "open_gripper": "Mở gripper",
    "close_gripper": "Đóng gripper",
    "wait": "Chờ",
    "home": "Về HOME",
    "point_joint": "Tới điểm (khớp)",
    "point_linear": "Đi thẳng tới điểm",
    "lift": "Nâng lên",
    "camera_pick": "Camera gắp vật",
    "camera_mold": "Camera tìm khuôn",
    "tray_take": "Lấy từ khay",
    "tray_place": "Đặt vào khay",
    "mold_drop": "Thả vào khuôn",
    # fixed steps of export/import lists
    "send_code": "Gửi lệnh lấy khuôn, chờ cảm biến",
    "run_belt": "Trả khuôn, cho băng tải chạy",
}
FIXED_TYPES = frozenset({"send_code", "run_belt"})
EDIT_TYPES = tuple(t for t in TITLES if t not in FIXED_TYPES)
POINT_TYPES = frozenset({"point_joint", "point_linear"})
TRAY_TYPES = frozenset({"tray_take", "tray_place"})
STATION_TYPES = frozenset({"camera_pick", "camera_mold", "tray_take", "tray_place", "mold_drop"})
MOVEJOINT_TYPES = STATION_TYPES | {"home", "point_joint"}   # these steps begin with a MoveJoint
MOTION_TYPES = MOVEJOINT_TYPES | {"point_linear", "lift"}


@dataclass
class Process:
    name: str
    kind: str = "normal"
    steps: list = field(default_factory=list)      # editable steps only
    points: dict = field(default_factory=dict)     # name -> pose

    def to_dict(self):
        return {"kind": self.kind, "steps": copy.deepcopy(self.steps), "points": copy.deepcopy(self.points)}

    def copy(self, name=None):
        return Process(self.name if name is None else name, self.kind, copy.deepcopy(self.steps),
                       copy.deepcopy(self.points))


@dataclass(frozen=True)
class Issue:
    step: int        # 1-based position in full_steps(); 0 = the whole list
    message: str

    def __str__(self):
        return f"Bước {self.step}: {self.message}" if self.step else self.message


def new_step(kind, point=None):
    step = {"type": kind}
    if kind == "wait":
        step["seconds"] = 1.0
    elif kind == "lift":
        step["mm"] = LIFT_DEFAULT_MM
    elif kind in POINT_TYPES:
        step["point"] = point or ""
    return step


def _number(step, key, limits, unit):
    value = step.get(key)
    low, high = limits
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
            or not low <= value <= high:
        return f"giá trị phải từ {low:g} đến {high:g} {unit}"
    return ""


def step_error(step):
    """Why one editable step is malformed, or ""."""
    if not isinstance(step, dict) or step.get("type") not in EDIT_TYPES:
        return "loại bước không biết"
    if step["type"] == "wait":
        return _number(step, "seconds", WAIT_STEP_SEC, "giây")
    if step["type"] == "lift":
        return _number(step, "mm", LIFT_STEP_MM, "mm")
    return ""


def from_dict(name, data):
    """A :class:`Process` from file data; DataFileError when malformed (never repaired)."""
    if not isinstance(data, dict) or data.get("kind") not in KINDS:
        raise DataFileError(f"list {name}: loại quy trình không hợp lệ")
    steps, points = data.get("steps"), data.get("points", {})
    if not isinstance(steps, list) or not isinstance(points, dict):
        raise DataFileError(f"list {name}: thiếu các bước hoặc các điểm")
    for number, step in enumerate(steps, 1):
        reason = step_error(step)
        if reason:
            raise DataFileError(f"list {name}, bước {number}: {reason}")
    clean = {str(key): clean_pose(value, key) for key, value in points.items()}
    return Process(str(name), data["kind"], copy.deepcopy(steps), clean)


def default_processes():
    def steps(*kinds):
        return [new_step(kind) for kind in kinds]
    return [
        Process("Xuất hàng", "export", steps("camera_pick", "tray_place", "home")),
        Process("Nhập hàng", "import", steps("camera_mold", "tray_take", "mold_drop", "home")),
    ]


def head_steps(kind):
    return [{"type": "open_gripper", "fixed": True}] + (
        [{"type": "send_code", "fixed": True}] if kind in ("export", "import") else [])


def full_steps(process):
    """Every step that runs, fixed ones included, in order."""
    tail = [{"type": "run_belt", "fixed": True}] if process.kind in ("export", "import") else []
    return head_steps(process.kind) + [dict(step) for step in process.steps] + tail


def step_title(step, slot=""):
    """Short operator text of one step."""
    kind = step["type"]
    title = TITLES[kind]
    if kind == "wait":
        return f"Chờ {float(step['seconds']):g} giây"
    if kind == "lift":
        return f"Nâng lên {float(step['mm']):g} mm"
    if kind in POINT_TYPES:
        return f"{title}: {step.get('point') or '—'}"
    return f"{title} {slot}".strip()


def uses(process, *kinds):
    return any(step["type"] in kinds for step in process.steps)


def check_process(process, tray_slots):
    """Safety problems of a list (spec 3.2), in step order; empty = it may run.

    ``tray_slots``: how many tray slots are taught.
    """
    issues = []
    holding = False
    mold_known = False
    at_home = True
    low = False             # next to a part: no MoveJoint until the arm is above it
    gripped_here = False    # a lone gripper step just happened here: only straight up is allowed
    here = None             # the taught TCP the arm is at, when known
    last_motion = None
    steps = full_steps(process)

    for index, step in enumerate(steps, 1):
        kind = step["type"]
        reason = "" if step.get("fixed") else step_error(step)
        if reason:
            issues.append(Issue(index, reason))
            continue
        point = None
        if kind in POINT_TYPES:
            point = process.points.get(step.get("point"))
            if point is None:
                issues.append(Issue(index, f"điểm “{step.get('point') or '—'}” chưa dạy"))
        if kind in TRAY_TYPES and not tray_slots:
            issues.append(Issue(index, "khay chưa dạy ô nào"))

        if kind in MOVEJOINT_TYPES and low:
            why = "vừa dùng gripper xong" if gripped_here else "robot đang ở thấp"
            issues.append(Issue(index, f"{why}, phải Nâng lên trước khi di chuyển"))
        if holding and kind in ("camera_pick", "camera_mold", "tray_take"):
            issues.append(Issue(index, "robot đang cầm vật"))
        if not holding and kind in ("tray_place", "mold_drop"):
            issues.append(Issue(index, "robot chưa cầm vật"))
        if kind == "mold_drop" and not mold_known:
            issues.append(Issue(index, "cần bước Camera tìm khuôn ở phía trước"))

        if kind == "point_linear":
            above = bool(here and point and validate_vertical_pair("dưới", here["tcp"], "trên", point["tcp"])[0])
            if gripped_here and not above:
                issues.append(Issue(index, "vừa dùng gripper xong, phải Nâng lên hoặc đi thẳng tới điểm ngay phía trên"))
            low, gripped_here = not above, False
        elif kind in ("open_gripper", "close_gripper"):
            if not at_home:
                low = gripped_here = True
        elif kind in MOTION_TYPES:     # lift or a step that begins with MoveJoint (and ends above)
            low = gripped_here = False

        if kind in MOTION_TYPES:
            at_home, last_motion = kind == "home", kind
            here = point
        if kind in ("close_gripper", "camera_pick", "tray_take"):
            holding = True
        elif kind in ("open_gripper", "tray_place", "mold_drop"):
            holding = False
        if kind == "camera_mold":
            mold_known = True
        elif kind == "mold_drop":
            mold_known = False      # it is full now

    if not process.steps:
        issues.append(Issue(0, "List chưa có bước nào"))
    elif last_motion != "home":
        issues.append(Issue(0, "Bước di chuyển cuối cùng phải là Về HOME"))
    if holding:
        issues.append(Issue(0, "Kết thúc list mà robot vẫn cầm vật"))
    return issues
