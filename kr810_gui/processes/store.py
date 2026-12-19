"""Saved process lists: ``<dir>/<name>.json``; deleted lists move to ``<dir>/deleted/``."""

import time
from pathlib import Path

from .files import DataFileError, read_json, write_json
from .model import default_processes, from_dict

FORBIDDEN = set('/\\:*?"<>|')


def check_name(name):
    """The trimmed list name, or DataFileError."""
    text = str(name or "").strip()
    if not text or len(text) > 40:
        raise DataFileError("tên list phải có từ 1 đến 40 ký tự")
    if text.startswith(".") or any(ch in FORBIDDEN or ord(ch) < 32 for ch in text):
        raise DataFileError('tên list không được có / \\ : * ? " < > | hoặc bắt đầu bằng dấu chấm')
    return text


class ProcessStore:
    def __init__(self, directory):
        self.directory = Path(directory)

    def _path(self, name):
        return self.directory / f"{check_name(name)}.json"

    def ensure_defaults(self):
        """First start only: write the two ready-made lists."""
        if not self.directory.exists():
            for process in default_processes():
                self.save(process)

    def names(self):
        return sorted(p.stem for p in self.directory.glob("*.json") if not p.name.startswith("."))

    def exists(self, name):
        return self._path(name).exists()

    def load(self, name):
        data = read_json(self._path(name))
        if data is None:
            raise DataFileError(f"không có list “{name}”")
        return from_dict(check_name(name), data)

    def save(self, process):
        from_dict(process.name, process.to_dict())     # never write what could not be read back
        write_json(self._path(process.name), process.to_dict())

    def duplicate(self, process):
        """Save a copy under a free name and return it."""
        base = f"{check_name(process.name)[:30].strip()} (bản sao)"
        name, n = base, 2
        while self.exists(name):
            name, n = f"{base} {n}", n + 1
        copy = process.copy(name)
        self.save(copy)
        return copy

    def delete(self, name):
        path = self._path(name)
        if not path.exists():
            raise DataFileError(f"không có list “{name}”")
        target = self.directory / "deleted" / f"{path.stem}-{time.strftime('%Y%m%d_%H%M%S')}.json"
        target.parent.mkdir(parents=True, exist_ok=True)
        n = 2
        while target.exists():
            target, n = target.with_name(f"{target.stem}-{n}.json"), n + 1
        path.replace(target)
