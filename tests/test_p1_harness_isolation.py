"""Isolation check for the P1 regression tests (tests/test_p1_*.py).

A fresh interpreter installs traps for network connections (TCP connect,
UDP sendto/sendmsg), process launches (subprocess, os.system/fork/exec/spawn)
and opens of the real runtime-data directories, proves with positive controls
that every trap detects its operation, then runs every discovered P1 module
and asserts:

* no trapped operation was attempted by the P1 tests;
* no ROS (rclpy, kr_msgs, sensor_msgs), Qt, camera/vision or KORD module was
  imported (the shell environment, including a sourced ROS 2, is inherited so
  an accidental import would succeed and be visible here).

Positive controls never perform a real operation: each one first verifies
that its trap is installed (identity check) and only then calls it; a missing
trap is reported without making the call. File controls target a decoy name
that does not exist inside the protected directory, so even a trap that is
installed but bypassed (e.g. Python 3.10 ``pathlib`` binding ``io.open`` in
its accessor) cannot read real runtime data.

Limitations: code in C extensions (e.g. a DDS middleware) or ``ctypes`` can
bypass Python-level traps; that case is covered only by the module-import
check. The P1 tests themselves may fail (they reproduce open defects); this
check only asserts that running them stayed offline.
"""

import json
import os
import subprocess
import sys
import textwrap
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
THIS_MODULE = Path(__file__).stem
FORBIDDEN_MODULE_PREFIXES = (
    "rclpy",
    "kr_msgs",
    "sensor_msgs",
    "PySide6",
    "cv2",
    "ultralytics",
    "onnxruntime",
    "torch",
    "kr810_gui.vision",
    "kr810_gui.ros_node",
    "kr810_gui.kord",
    "kr810_gui.ui",
)
EXPECTED_CONTROLS = {
    "socket.connect",
    "socket.connect_ex",
    "socket.sendto",
    "socket.sendmsg",
    "socket.create_connection",
    "subprocess.Popen",
    "os.system",
    "os.fork",
    "os.execv",
    "os.posix_spawn",
    "open-real-runtime-file",
    "Path.read_text-real-runtime-file",
    "os.open-real-runtime-file",
}


# The only file name the probe ever opens inside a protected directory.
DECOY_NAME = "__p1_isolation_probe_decoy_does_not_exist__"
# Real runtime-data file names that must never appear in the probe.
REAL_RUNTIME_FILE_NAMES = ("phase1_points.json", "mqtt_flow.json", "telemetry")


def p1_modules():
    return sorted(
        f"tests.{path.stem}"
        for path in (ROOT / "tests").glob("test_p1_*.py")
        if path.stem != THIS_MODULE
    )


PROBE = textwrap.dedent(
    r"""
    import builtins, io, json, os, socket, subprocess, sys, unittest
    from pathlib import Path

    attempts = []
    REAL_DIRS = [
        str(Path.home() / ".config" / "kr810_control"),
        str(Path.home() / ".local" / "share" / "kr810_control"),
    ]

    def trap(kind):
        def blocked(*args, **kwargs):
            attempts.append(kind)
            raise OSError(f"P1 isolation: {kind} blocked")
        blocked.p1_trap = kind
        return blocked

    for name in ("connect", "connect_ex", "sendto", "sendmsg"):
        setattr(socket.socket, name, trap(f"socket.{name}"))
    socket.create_connection = trap("socket.create_connection")
    subprocess.Popen.__init__ = trap("subprocess.Popen")
    for name in ("system", "fork", "forkpty", "execv", "execve", "execvp", "execvpe",
                 "posix_spawn", "posix_spawnp", "spawnv", "spawnve"):
        if hasattr(os, name):
            setattr(os, name, trap(f"os.{name}"))

    def is_real(path):
        try:
            text = os.fsdecode(os.path.abspath(os.fspath(path)))
        except TypeError:
            return False
        return any(text == d or text.startswith(d + os.sep) for d in REAL_DIRS)

    real_io_open, real_os_open = io.open, os.open

    def guarded_open(file, *args, **kwargs):
        if not isinstance(file, int) and is_real(file):
            attempts.append("open-real-runtime-file")
            raise OSError("P1 isolation: real runtime file blocked")
        return real_io_open(file, *args, **kwargs)
    guarded_open.p1_trap = "open"

    def guarded_os_open(path, *args, **kwargs):
        if is_real(path):
            attempts.append("os.open-real-runtime-file")
            raise OSError("P1 isolation: real runtime file blocked")
        return real_os_open(path, *args, **kwargs)
    guarded_os_open.p1_trap = "os.open"

    io.open = builtins.open = guarded_open
    os.open = guarded_os_open
    # Python 3.10 pathlib binds io.open at import time in its accessor, so
    # Path.open/read_text/write_text bypass the io.open patch above.
    import pathlib
    _accessor = getattr(pathlib, "_NormalAccessor", None)
    if _accessor is not None and hasattr(_accessor, "open"):
        _accessor.open = staticmethod(guarded_open)
    path_open = _accessor.open if _accessor is not None and hasattr(_accessor, "open") else io.open

    # ---- positive controls: trap installed? then prove it records -------
    controls = {}
    PROBE_ADDR = ("192.0.2.1", 9)  # TEST-NET-1; never actually contacted
    # Decoy inside the protected directory. It does not exist, so even a
    # missing trap could not read any real runtime data.
    DECOY_FILE = Path(REAL_DIRS[0]) / DECOY_NAME

    def control(name, installed, call, record=None):
        if not getattr(installed, "p1_trap", None):
            controls[name] = "TRAP NOT INSTALLED (not called)"
            return
        before = list(attempts)
        try:
            call()
        except OSError:
            pass
        except Exception as exc:
            controls[name] = f"unexpected {type(exc).__name__}"
            return
        new = attempts[len(before):]
        controls[name] = "detected" if (record or name) in new else f"not recorded: {new}"

    control("socket.connect", socket.socket.connect, lambda: socket.socket.connect(None, PROBE_ADDR))
    control("socket.connect_ex", socket.socket.connect_ex, lambda: socket.socket.connect_ex(None, PROBE_ADDR))
    control("socket.sendto", socket.socket.sendto, lambda: socket.socket.sendto(None, b"x", PROBE_ADDR))
    control("socket.sendmsg", socket.socket.sendmsg, lambda: socket.socket.sendmsg(None, [b"x"], [], 0, PROBE_ADDR))
    control("socket.create_connection", socket.create_connection, lambda: socket.create_connection(PROBE_ADDR, 0.01))
    control("subprocess.Popen", subprocess.Popen.__init__, lambda: subprocess.Popen(["/bin/true"]))
    control("os.system", os.system, lambda: os.system("true"))
    control("os.fork", os.fork, lambda: os.fork())
    control("os.execv", os.execv, lambda: os.execv("/bin/true", ["true"]))
    control("os.posix_spawn", os.posix_spawn, lambda: os.posix_spawn("/bin/true", ["true"], {}))
    control("open-real-runtime-file", builtins.open, lambda: open(DECOY_FILE))
    control("Path.read_text-real-runtime-file", path_open, lambda: DECOY_FILE.read_text(),
            record="open-real-runtime-file")
    control("os.open-real-runtime-file", os.open, lambda: os.open(str(DECOY_FILE), os.O_RDONLY))

    attempts.clear()
    suite = unittest.defaultTestLoader.loadTestsFromNames(MODULES)
    result = unittest.TextTestRunner(stream=io.StringIO(), verbosity=0).run(suite)
    print("P1_ISOLATION=" + json.dumps({
        "controls": controls,
        "attempts": attempts,
        "modules": sorted(sys.modules),
        "ran": result.testsRun,
        "errors": [str(test) for test, _ in result.errors],
    }))
    """
)


class ProbeDecoyTests(unittest.TestCase):
    """Static self-check (no file-system access): file controls use the decoy only."""

    def test_probe_names_no_real_runtime_file(self):
        for name in REAL_RUNTIME_FILE_NAMES:
            self.assertNotIn(name, PROBE)
            self.assertNotIn(name, DECOY_NAME)

    def test_every_file_control_targets_the_decoy(self):
        file_controls = [line for line in PROBE.splitlines() if line.startswith("control(") and "file" in line]
        self.assertEqual(len(file_controls), 3)
        for line in file_controls:
            self.assertIn("DECOY_FILE", line)
        self.assertIn("DECOY_FILE = Path(REAL_DIRS[0]) / DECOY_NAME", PROBE)


class P1HarnessIsolationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.modules = p1_modules()
        code = f"MODULES = {cls.modules!r}\nDECOY_NAME = {DECOY_NAME!r}\n" + PROBE
        completed = subprocess.run(
            [sys.executable, "-c", code],
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=300,
            # Inherit the shell environment (including a sourced ROS 2) so an
            # accidental rclpy import would succeed and be detected below.
            env=dict(os.environ, QT_QPA_PLATFORM="offscreen"),
        )
        lines = [line for line in completed.stdout.splitlines() if line.startswith("P1_ISOLATION=")]
        cls.report = json.loads(lines[-1].split("=", 1)[1]) if lines else None
        cls.diagnostics = f"stdout:\n{completed.stdout[-2000:]}\nstderr:\n{completed.stderr[-2000:]}"

    def setUp(self):
        self.assertIsNotNone(self.report, f"probe produced no report\n{self.diagnostics}")

    def test_discovers_the_p1_modules(self):
        for expected in ("test_p1_gripper_pulse", "test_p1_jog_stop_race", "test_p1_jog_task_interlock"):
            self.assertIn(f"tests.{expected}", self.modules)
        self.assertGreater(self.report["ran"], 0)
        self.assertEqual(self.report["errors"], [], "P1 tests raised errors (not failures) under isolation")

    def test_every_trap_detects_its_operation(self):
        controls = self.report["controls"]
        self.assertEqual(set(controls), EXPECTED_CONTROLS)
        broken = {name: state for name, state in controls.items() if state != "detected"}
        self.assertEqual(broken, {}, "isolation traps failed their positive controls")

    def test_p1_tests_attempt_no_network_process_or_runtime_file_access(self):
        self.assertEqual(self.report["attempts"], [])

    def test_p1_tests_import_no_ros_qt_vision_or_kord_module(self):
        imported = [
            name
            for name in self.report["modules"]
            if any(name == p or name.startswith(p + ".") for p in FORBIDDEN_MODULE_PREFIXES)
        ]
        self.assertEqual(imported, [], f"P1 tests imported forbidden modules: {imported}")


if __name__ == "__main__":
    unittest.main()
