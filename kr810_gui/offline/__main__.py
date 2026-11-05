#!/usr/bin/env python3
"""Run the operator GUI against the offline simulated cell.

    python3 -m kr810_gui.offline                  # manual trigger only
    python3 -m kr810_gui.offline --auto-trigger 2 # simulated ESP32 fires 2 s after arming
    python3 -m kr810_gui.offline --time-scale 3   # robot moves 3x faster

No ROS, robot, KORD or MQTT broker is used. Runtime data lives in a sandbox
(default ``~/.local/share/kr810_control/offline``), never in
``~/.config/kr810_control``.
"""

import argparse
import os
import sys


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sandbox", default=None, help="offline runtime-data directory")
    parser.add_argument("--auto-trigger", type=float, default=None, metavar="SEC",
                        help="simulated ESP32 publishes the trigger SEC seconds after EXPORT/IMPORT is armed")
    parser.add_argument("--time-scale", type=float, default=1.0,
                        help="simulation speed factor for robot motion (default 1.0)")
    parser.add_argument("--vision", default=None, type=_offline_vision_source, metavar="SOURCE",
                        help="observe-only vision source: synthetic | file:PATH | folder:PATH (no USB camera)")
    parser.add_argument("--detector", default="null", choices=("null", "simulated"),
                        help="vision detector in the app environment (default null)")
    return parser.parse_args(argv)


def _offline_vision_source(value):
    if value == "synthetic" or value.startswith(("file:", "folder:")):
        return value
    raise argparse.ArgumentTypeError("offline vision accepts synthetic, file:PATH or folder:PATH only")


def apply_vision_args(args, environ):
    """Translate --vision/--detector into KR810_VISION_* (before settings import).

    The offline launcher never opens a camera: without --vision, vision is off
    even if KR810_VISION_* were inherited from the shell or .env.local.
    """
    environ["KR810_VISION_ALLOW_USB"] = "0"
    if not args.vision:
        environ["KR810_VISION_SOURCE"] = ""
        return
    environ["KR810_VISION_SOURCE"] = args.vision
    environ["KR810_VISION_DETECTOR"] = args.detector


def main(argv=None):
    args = parse_args(argv)

    # Must happen before any kr810_gui.settings import.
    from .sandbox import configure_sandbox

    sandbox = configure_sandbox(args.sandbox)
    apply_vision_args(args, os.environ)

    if os.environ.get("XDG_SESSION_TYPE", "").lower() == "wayland":
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")

    from PySide6.QtWidgets import QApplication

    from ..gui import RobotGUI
    from .backend import OfflineBackend

    app = QApplication(sys.argv)
    backend = OfflineBackend(time_scale=args.time_scale, auto_trigger_delay_sec=args.auto_trigger)
    gui = RobotGUI(backend)
    gui.setWindowTitle(f"{gui.windowTitle()} — OFFLINE SIMULATION")
    backend.set_gui(gui)
    gui.add_log(f"OFFLINE SIMULATION: no robot, ROS or broker is used. Sandbox: {sandbox}")
    if args.auto_trigger is None:
        gui.add_log("Simulated ESP32: manual. Use the MQTT tab button to publish the trigger.")
    else:
        gui.add_log(f"Simulated ESP32: auto trigger {args.auto_trigger:.1f} s after arming.")
    gui.show()
    rc = app.exec()
    gui.vision.stop()
    backend.shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
