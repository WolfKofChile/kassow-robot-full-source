#!/usr/bin/env python3
import os
import sys
import threading

# VTK's Qt widget on this Ubuntu setup uses the X/GLX render window.  When the
# desktop session is Wayland, prefer Qt's xcb backend so Qt and VTK use the same
# window-system path.  The user can still override QT_QPA_PLATFORM explicitly.
if os.environ.get("XDG_SESSION_TYPE", "").lower() == "wayland":
    os.environ.setdefault("QT_QPA_PLATFORM", "xcb")

import rclpy
from rclpy.executors import MultiThreadedExecutor
from PySide6.QtWidgets import QApplication

from .gui import RobotGUI
from .ros_node import RosNode


def main(args=None):
    rclpy.init(args=args)
    app = QApplication(sys.argv)

    ros = RosNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(ros)
    spin_thread = threading.Thread(
        target=executor.spin,
        daemon=True,
        name="ros2-executor",
    )
    spin_thread.start()

    gui = RobotGUI(ros)
    ros.set_gui(gui)
    gui.show()

    rc = app.exec()

    ros.shutdown()
    executor.shutdown(timeout_sec=2.0)
    executor.remove_node(ros)
    ros.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    spin_thread.join(timeout=2.0)
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
