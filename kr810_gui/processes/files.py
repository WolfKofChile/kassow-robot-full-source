"""Atomic JSON files for the process data (temp file + rename)."""

import json
import os
import tempfile
from pathlib import Path


class DataFileError(ValueError):
    """A data file is unreadable or holds invalid values (message = reason, shown to the operator)."""


def read_json(path):
    """The decoded file, or None when it does not exist."""
    path = Path(path)
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as exc:
        raise DataFileError(f"file {path} hỏng hoặc không đọc được: {exc}") from None


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(data, handle, indent=2, ensure_ascii=False, allow_nan=False)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
