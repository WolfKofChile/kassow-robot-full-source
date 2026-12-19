"""Warehouse settings and the 12-character commands the application sends.

Spec: docs/superpowers/specs/2026-12-18-warehouse-cell-commands-design.md (format) and
2026-12-19-warehouse-return-tray-design.md (when). Cell = station letter + side (L/R) + 2-digit number, e.g. GR70.
  RFID   0000 + cell + 0000
  export 0 + station + 2 + 0 + cell (source) + 0000
  import 0 + station + 1 + 0 + 0000 + cell (destination)
EXPORT and IMPORT runs alike: export at the start (the warehouse brings the tray out), RFID then import at the end
(the tray goes back into the same cell).
"""

import math
from dataclasses import asdict, dataclass, replace

from ..mqtt.flow_config import MqttFlowConfigError, _validate_topic
from ..settings.process import (
    SENSOR_WAIT_DEFAULT_SEC,
    SENSOR_WAIT_SEC,
    WAREHOUSE_CELL_NUMBERS,
    WAREHOUSE_STATION_LETTER_DEFAULT,
    WAREHOUSE_STATION_NUMBER_DEFAULT,
)
from .files import DataFileError, read_json, write_json

MODE_APP, MODE_WAREHOUSE = "app", "warehouse"
SIDES = ("L", "R")
DEFAULT_SIDE, DEFAULT_NUMBER = "R", 1


def _check_number(number):
    low, high = WAREHOUSE_CELL_NUMBERS
    if isinstance(number, bool) or not isinstance(number, int) or not low <= number <= high:
        raise ValueError(f"số ô phải từ {low} đến {high}")


def cell_name(letter, side, number):
    """``"GR70"``; ValueError for a side other than L/R or a number outside 1–99."""
    if side not in SIDES:
        raise ValueError("bên phải là L hoặc R")
    _check_number(number)
    return f"{letter}{side}{number:02d}"


@dataclass(frozen=True)
class Warehouse:
    mode: str = MODE_APP
    topic: str = ""
    wait_sec: float = SENSOR_WAIT_DEFAULT_SEC
    station_letter: str = WAREHOUSE_STATION_LETTER_DEFAULT
    station_number: int = WAREHOUSE_STATION_NUMBER_DEFAULT
    last_side: str = DEFAULT_SIDE
    last_number: int = DEFAULT_NUMBER

    def to_dict(self):
        return asdict(self)

    def cell(self, side, number):
        return cell_name(self.station_letter, side, number)

    def fetch_messages(self, side, number):
        """Start of a run: ``((payload, "export"),)`` — the warehouse brings the tray of that cell out."""
        return ((f"0{self.station_number}20{self.cell(side, number)}0000", "export"),)

    def return_messages(self, side, number):
        """End of a completed run, in order: RFID write, then import of the tray into the same cell."""
        cell = self.cell(side, number)
        return ((f"0000{cell}0000", "RFID"), (f"0{self.station_number}100000{cell}", "import"))


def validate_warehouse(data, flow_config):
    """:class:`Warehouse` or DataFileError (message in Vietnamese). ``flow_config`` is accepted for symmetry
    with the other process files; generated messages are checked against it when a run is prepared."""
    del flow_config
    if not isinstance(data, dict):
        raise DataFileError("cài đặt kho phải là một bảng giá trị")
    mode = data.get("mode", MODE_APP)
    if mode not in (MODE_APP, MODE_WAREHOUSE):
        raise DataFileError("kiểu gửi lệnh không hợp lệ")
    wait = data.get("wait_sec", SENSOR_WAIT_DEFAULT_SEC)
    low, high = SENSOR_WAIT_SEC
    if isinstance(wait, bool) or not isinstance(wait, (int, float)) or not math.isfinite(wait) \
            or not low <= wait <= high:
        raise DataFileError(f"thời gian chờ phải từ {low:g} đến {high:g} giây")
    letter = str(data.get("station_letter", WAREHOUSE_STATION_LETTER_DEFAULT) or "").strip().upper()
    if len(letter) != 1 or not "A" <= letter <= "Z":
        raise DataFileError("chữ trạm phải là một chữ cái A–Z")
    station = data.get("station_number", WAREHOUSE_STATION_NUMBER_DEFAULT)
    if isinstance(station, bool) or not isinstance(station, int) or not 1 <= station <= 9:
        raise DataFileError("số trạm phải là một chữ số 1–9")
    topic = str(data.get("topic") or "").strip()
    if topic:
        try:
            topic = _validate_topic(topic, "Topic gửi lệnh")
        except MqttFlowConfigError as exc:
            raise DataFileError(_vietnamese(str(exc))) from None
    side, number = data.get("last_side", DEFAULT_SIDE), data.get("last_number", DEFAULT_NUMBER)
    try:
        cell_name(letter, side, number)
    except ValueError:      # only a convenience: never a reason to refuse the settings
        side, number = DEFAULT_SIDE, DEFAULT_NUMBER
    return Warehouse(mode, topic, float(wait), letter, station, side, number)


def _vietnamese(text):
    for english, vietnamese in (("must not be empty", "không được để trống"), ("is longer than", "dài quá"),
                                ("characters", "ký tự"), ("must be an exact topic (no + or # wildcards)",
                                                          "không được có + hoặc #"),
                                ("must not be a broker system ($) topic", "không được bắt đầu bằng $"),
                                ("must not contain spaces or control characters", "không được có khoảng trắng"),
                                ("must not use the application status/command prefix", "không được dùng topic riêng của app"),
                                ("must be single-line printable text", "phải là chữ trên một dòng")):
        text = text.replace(english, vietnamese)
    return text


class WarehouseRepository:
    def __init__(self, path, legacy_path=None):
        self.path, self.legacy_path = path, legacy_path

    def load(self, flow_config):
        data = read_json(self.path)
        if data is None:
            return self._from_legacy(flow_config)
        return validate_warehouse(data, flow_config)

    def _from_legacy(self, flow_config):
        """First start after the item-code table: keep its mode, topic and wait, ignore its codes."""
        if self.legacy_path is None:
            return Warehouse()
        try:
            old = read_json(self.legacy_path)
        except DataFileError:
            return Warehouse()
        if not isinstance(old, dict):
            return Warehouse()
        data = {}
        for key in ("mode", "topic", "wait_sec"):
            if key in old:
                try:
                    validate_warehouse({key: old[key]}, flow_config)
                except DataFileError:
                    continue
                data[key] = old[key]
        return validate_warehouse(data, flow_config)

    def save(self, data, flow_config):
        """Validate and write the operator's settings; the remembered cell is kept."""
        if not isinstance(data, dict):
            raise DataFileError("cài đặt kho phải là một bảng giá trị")
        try:            # a damaged file must not block the operator from writing a valid one
            current = self.load(flow_config) if self.path.exists() else Warehouse()
        except DataFileError:
            current = Warehouse()
        merged = {"last_side": current.last_side, "last_number": current.last_number, **data}
        warehouse = validate_warehouse(merged, flow_config)
        if warehouse.mode == MODE_APP and not warehouse.topic:
            raise DataFileError("Topic gửi lệnh không được để trống")
        write_json(self.path, warehouse.to_dict())
        return warehouse

    def remember_cell(self, warehouse, side, number):
        warehouse.cell(side, number)            # ValueError for an invalid cell
        warehouse = replace(warehouse, last_side=side, last_number=number)
        write_json(self.path, warehouse.to_dict())
        return warehouse
