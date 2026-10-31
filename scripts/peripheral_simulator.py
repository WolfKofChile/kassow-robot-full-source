#!/usr/bin/env python3
"""Source-tree launcher for the safe-by-default peripheral simulator."""

from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from kr810_gui.simulation.cli import main


if __name__ == "__main__":
    raise SystemExit(main())
