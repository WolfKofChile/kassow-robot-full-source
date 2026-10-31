"""Offline development backend: the production application core on a simulated cell.

Run the GUI without robot, ROS or broker::

    python3 -m kr810_gui.offline --auto-trigger 2

Import :mod:`kr810_gui.offline.sandbox` first (settings-free) when the
runtime-data paths must be redirected; this package ``__init__`` deliberately
imports nothing so that remains possible.
"""
