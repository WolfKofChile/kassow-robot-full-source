"""Compatibility entry points for the split Qt UI."""

from .ui.main_window import RobotGUI
from .ui.teach_controls import CustomMotionDialog

__all__ = ["RobotGUI", "CustomMotionDialog"]
