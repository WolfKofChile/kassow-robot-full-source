"""Lifecycle and parsing for the native read-only KORD heartbeat helper."""

import math
import shutil
import subprocess
import threading
import time
from dataclasses import dataclass
from pathlib import Path

from ..settings.kord import KORD_ROBOT_IP, KORD_ROBOT_PORT, KORD_SESSION_ID


@dataclass(frozen=True)
class KordLine:
    kind: str
    joints_deg: tuple = ()
    master_speed_pct: object = None


def parse_kord_line(raw_line):
    line = str(raw_line).strip()
    if line == "READY":
        return KordLine("ready")
    if not line.startswith("J,"):
        return KordLine("ignored")
    parts = line.split(",")
    if len(parts) not in (8, 9):
        return KordLine("ignored")
    try:
        joints = tuple(float(value) for value in parts[1:8])
        master_raw = float(parts[8]) if len(parts) == 9 else None
    except ValueError:
        return KordLine("ignored")
    master_pct = None
    if master_raw is not None and math.isfinite(master_raw):
        value = master_raw * 100.0 if abs(master_raw) <= 1.5 else master_raw
        master_pct = max(0.0, min(100.0, value))
    return KordLine("joints", joints, master_pct)


class KordRealtimeAdapter:
    """Own the helper process while exposing only realtime feedback callbacks."""

    def __init__(
        self,
        *,
        robot_ip=KORD_ROBOT_IP,
        robot_port=KORD_ROBOT_PORT,
        session_id=KORD_SESSION_ID,
        on_sample=None,
        on_log=None,
        monotonic=time.monotonic,
        sleep=time.sleep,
        run=subprocess.run,
        popen=subprocess.Popen,
    ):
        self.robot_ip = str(robot_ip)
        self.robot_port = int(robot_port)
        self.session_id = int(session_id)
        self.on_sample = on_sample
        self.on_log = on_log
        self._monotonic = monotonic
        self._sleep = sleep
        self._run = run
        self._popen = popen
        self.process = None
        self.reader_thread = None
        self.stderr_thread = None
        self.ready = False
        self.last_error = ""
        self.owned = False
        self.exit_logged = False
        self.starting = False
        self.next_retry_monotonic = 0.0
        self.last_sample_monotonic = 0.0
        self.joints_deg = None
        self.master_speed_pct = None
        self.source_kind = None

    def _log(self, text):
        if callable(self.on_log):
            self.on_log(str(text))

    def native_paths(self):
        native_dir = Path(__file__).resolve().parents[1] / "native"
        return native_dir / "kord_joint_stream.cpp", native_dir / "kord_joint_stream"

    def build_reader(self):
        source, binary = self.native_paths()
        if binary.is_file() and binary.stat().st_mtime >= source.stat().st_mtime:
            return True, str(binary)
        compiler = shutil.which("g++")
        if compiler is None:
            return False, "g++ not found"
        command = [
            compiler, "-std=c++17", "-O2", "-Wall", "-Wextra",
            str(source),
            "-I/usr/local/include", "-I/usr/local/include/kord/asio",
            "-L/usr/local/lib", "-Wl,-rpath,/usr/local/lib",
            "-lkord-api", "-lkord-protocol", "-pthread", "-o", str(binary),
        ]
        try:
            result = self._run(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=45,
                check=False,
            )
        except Exception as exc:
            return False, f"build failed: {type(exc).__name__}: {exc}"
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or "unknown compiler error").strip()
            return False, detail[-800:]
        return True, str(binary)

    def ensure_started(self, force=False):
        now = self._monotonic()
        if self.live(max_age_sec=0.75):
            return
        if self.owned and self.process is not None:
            exit_code = self.process.poll()
            if exit_code is None:
                return
            if not self.exit_logged:
                self.exit_logged = True
                detail = f" ({self.last_error})" if self.last_error else ""
                self._log(
                    f"Realtime joints: direct KORD reader exited with code "
                    f"{exit_code}{detail}; retrying"
                )
            self.owned = False
            self.process = None
            self.source_kind = None
            self.ready = False
            self.starting = False
        if self.starting:
            return
        if not force and now < self.next_retry_monotonic:
            return
        self.starting = True
        self.next_retry_monotonic = now + 5.0
        threading.Thread(
            target=self.start_reader,
            daemon=True,
            name="kord-direct-reader-start",
        ).start()

    def start_reader(self):
        ok, detail = self.build_reader()
        if not ok:
            self.last_error = detail
            self.starting = False
            self._log(f"Realtime joints: direct KORD reader unavailable: {detail}")
            return
        command = [detail, self.robot_ip, str(self.robot_port), str(self.session_id)]
        try:
            process = self._popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except Exception as exc:
            self.last_error = f"start failed: {type(exc).__name__}: {exc}"
            self.starting = False
            self._log(f"Realtime joints: {self.last_error}")
            return
        self.process = process
        self.source_kind = "direct"
        self.owned = True
        self.starting = False
        self.exit_logged = False
        self.ready = False
        self._log("Realtime joints: starting direct read-only KORD heartbeat stream…")
        self.reader_thread = threading.Thread(
            target=self.read_stdout, args=(process,), daemon=True, name="kord-joint-stdout"
        )
        self.stderr_thread = threading.Thread(
            target=self.read_stderr, args=(process,), daemon=True, name="kord-joint-stderr"
        )
        self.reader_thread.start()
        self.stderr_thread.start()
        threading.Thread(
            target=self.verify_reader,
            args=(process,),
            daemon=True,
            name="kord-joint-health",
        ).start()

    def handle_stdout_line(self, raw_line):
        parsed = parse_kord_line(raw_line)
        if parsed.kind == "ready":
            self.ready = True
            self.starting = False
            self._log("✓ Realtime joints: direct KORD stream CONNECTED")
        elif parsed.kind == "joints":
            now = self._monotonic()
            self.joints_deg = list(parsed.joints_deg)
            if parsed.master_speed_pct is not None:
                self.master_speed_pct = parsed.master_speed_pct
            self.last_sample_monotonic = now
            if callable(self.on_sample):
                self.on_sample(
                    list(parsed.joints_deg), parsed.master_speed_pct, now
                )
        return parsed

    def read_stdout(self, process):
        try:
            if process.stdout is None:
                return
            for raw in process.stdout:
                self.handle_stdout_line(raw)
        except Exception as exc:
            self.last_error = f"stdout reader: {type(exc).__name__}: {exc}"

    def read_stderr(self, process):
        try:
            if process.stderr is None:
                return
            for raw in process.stderr:
                line = raw.strip()
                if line:
                    self.last_error = line
        except Exception:
            pass

    def verify_reader(self, process):
        self._sleep(6.0)
        if process is not self.process or process.poll() is not None:
            return
        if self.ready and self.live(max_age_sec=1.0):
            return
        detail = self.last_error or "no KORD joint heartbeat received within 6 s"
        self._log(f"Realtime joints: direct KORD stream did not become live: {detail}")
        self._terminate(process)
        self.owned = False
        self.process = None
        self.source_kind = None
        self.ready = False
        self.starting = False
        self.next_retry_monotonic = self._monotonic() + 2.0

    def live(self, max_age_sec=0.75):
        process = self.process
        return (
            self.source_kind == "direct"
            and self.owned
            and self.ready
            and process is not None
            and process.poll() is None
            and self.last_sample_monotonic > 0.0
            and self._monotonic() - self.last_sample_monotonic <= float(max_age_sec)
        )

    def wait_for_feedback(self, timeout_sec=5.0):
        self.ensure_started(force=True)
        deadline = self._monotonic() + float(timeout_sec)
        while self._monotonic() < deadline:
            if self.live():
                return True
            self._sleep(0.05)
        return self.live()

    def start_ros_fallback(self):
        """Compatibility helper; direct KORD remains required for motion gating."""
        ros2 = shutil.which("ros2")
        if not ros2:
            self._log("Realtime joints: no direct KORD reader and ros2 executable not found")
            return False
        command = [
            ros2,
            "run",
            "kord_joint_state_publisher",
            "kord_joint_state_publisher",
            "--ros-args",
            "-p",
            f"robot_ip:={self.robot_ip}",
            "-p",
            f"robot_port:={self.robot_port}",
            "-p",
            f"session_id:={self.session_id}",
        ]
        try:
            self.process = self._popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            self.owned = True
            self.source_kind = "ros_fallback"
            self._log("Realtime joints: direct KORD failed; started ROS /joint_states fallback")
            return True
        except Exception as exc:
            self._log(f"Realtime joints: fallback could not start: {type(exc).__name__}: {exc}")
            return False

    @staticmethod
    def _terminate(process):
        try:
            process.terminate()
            process.wait(timeout=1.0)
        except Exception:
            try:
                process.kill()
            except Exception:
                pass

    def stop(self):
        process = self.process
        if self.owned and process is not None and process.poll() is None:
            self._terminate(process)
        self.process = None
        self.owned = False
        self.ready = False
        self.source_kind = None
