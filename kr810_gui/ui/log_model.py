"""Operator log entries with a display level and filters.

The level is a presentation heuristic over the existing log text; it does
not change what is logged or recorded in telemetry. Pure module.
"""

import time
from collections import deque
from dataclasses import dataclass

ERROR_WORDS = ("✗", "rejected", "failed", "thất bại", "không lưu được", "không đọc được",
               "internal error", "exception", "traceback", "lỗi")
WARN_WORDS = ("abort", "not available", "unavailable", "stale", "timeout", "chưa live",
              "đã hủy", "dừng", "missing", "thiếu", "warning")
OK_PREFIXES = ("✓", "hoàn tất")
LEVELS = ("error", "warn", "ok", "info")


def classify(text):
    lowered = str(text).lower()
    if any(word in lowered for word in ERROR_WORDS):
        return "error"
    if any(word in lowered for word in WARN_WORDS):
        return "warn"
    if lowered.lstrip().startswith(OK_PREFIXES):
        return "ok"
    return "info"


@dataclass(frozen=True)
class LogEntry:
    when: float
    level: str
    text: str
    id: int = 0

    @property
    def first_line(self):
        return self.text.split("\n", 1)[0]

    @property
    def extra_lines(self):
        return self.text.count("\n")

    @property
    def clock(self):
        return time.strftime("%H:%M:%S", time.localtime(self.when))


class LogModel:
    FILTERS = ("all", "issues")

    def __init__(self, max_entries=3000):
        self._entries = deque(maxlen=int(max_entries))
        self._next_id = 1

    def add(self, text, when=None):
        text = str(text).rstrip()
        entry = LogEntry(time.time() if when is None else float(when), classify(text), text, self._next_id)
        self._next_id += 1
        self._entries.append(entry)
        return entry

    def clear(self):
        self._entries.clear()

    @staticmethod
    def matches(entry, filter_key):
        return filter_key != "issues" or entry.level in ("error", "warn")

    def ids(self):
        return {entry.id for entry in self._entries}

    def visible(self, filter_key="all"):
        return [entry for entry in self._entries if self.matches(entry, filter_key)]

    def counts(self):
        totals = {level: 0 for level in LEVELS}
        for entry in self._entries:
            totals[entry.level] += 1
        return totals
