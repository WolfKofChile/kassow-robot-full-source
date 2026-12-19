"""The offline mode must never touch the real ~/.config/kr810_control data.

Each check runs in a fresh interpreter because settings read the environment
at import time.
"""

import subprocess
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def run(code):
    return subprocess.run(
        [sys.executable, "-c", textwrap.dedent(code)],
        cwd=ROOT,
        capture_output=True,
        text=True,
        timeout=60,
    )


class OfflineSandboxTests(unittest.TestCase):
    def test_sandbox_redirects_all_runtime_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = run(
                f"""
                from kr810_gui.offline.sandbox import configure_sandbox
                base = configure_sandbox({tmp!r})
                from kr810_gui.settings import runtime
                import os
                assert str(runtime.PHASE1_POINTS_PATH).startswith({tmp!r}), runtime.PHASE1_POINTS_PATH
                assert str(runtime.MQTT_FLOW_CONFIG_PATH).startswith({tmp!r})
                assert os.environ["KR810_TELEMETRY_DIR"].startswith({tmp!r})
                assert str(runtime.POSE_CAPTURE_DIR).startswith({tmp!r}), runtime.POSE_CAPTURE_DIR
                assert ".config/kr810_control" not in str(runtime.PHASE1_POINTS_PATH)
                print("OK")
                """
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("OK", result.stdout)
            self.assertTrue((Path(tmp) / "phase1_points.json").is_file())

    def test_sandbox_refuses_after_settings_were_imported(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = run(
                f"""
                import os
                os.environ["KR810_PHASE1_POINTS_PATH"] = "/nonexistent/real/phase1_points.json"
                import kr810_gui.settings.runtime
                from kr810_gui.offline.sandbox import configure_sandbox
                try:
                    configure_sandbox({tmp!r})
                except RuntimeError as exc:
                    print("REFUSED", exc)
                """
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("REFUSED", result.stdout)

    def test_offline_package_init_imports_nothing(self):
        source = (ROOT / "kr810_gui" / "offline" / "__init__.py").read_text(encoding="utf-8")
        self.assertNotIn("import", source.split('"""')[-1])


if __name__ == "__main__":
    unittest.main()
