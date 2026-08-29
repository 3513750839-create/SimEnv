#!/usr/bin/env python3

from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import tempfile
import textwrap
import unittest


PACKAGE_DIR = Path(__file__).resolve().parents[1]
SCRIPT_PATH = PACKAGE_DIR / "scripts" / "start_rviz.sh"
CONFIG_PATH = PACKAGE_DIR / "config" / "competition_mapping.rviz"


class RvizLauncherTest(unittest.TestCase):
    def setUp(self):
        self.tempdir = tempfile.TemporaryDirectory()
        self.root = Path(self.tempdir.name)
        self.workspace = self.root / "workspace"
        self.bin_dir = self.root / "bin"
        self.workspace.mkdir()
        self.bin_dir.mkdir()
        self.arguments_file = self.root / "rviz-arguments.txt"
        fake_rviz = self.bin_dir / "rviz"
        fake_rviz.write_text(
            textwrap.dedent(
                """\
                #!/usr/bin/env bash
                printf '%s\n' "$@" > "$RVIZ_ARGUMENTS_FILE"
                exec sleep 30
                """
            ),
            encoding="utf-8",
        )
        fake_rviz.chmod(0o755)

    def tearDown(self):
        pid_file = self.workspace / "logs" / "competition_rviz.pid"
        if pid_file.exists():
            try:
                os.kill(int(pid_file.read_text().strip()), signal.SIGTERM)
            except (ProcessLookupError, ValueError):
                pass
        self.tempdir.cleanup()

    def environment(self):
        environment = os.environ.copy()
        environment.update(
            {
                "PATH": f"{self.bin_dir}:{environment['PATH']}",
                "DISPLAY": ":99",
                "ENABLE_RVIZ": "true",
                "RVIZ_ARGUMENTS_FILE": str(self.arguments_file),
                "RVIZ_START_CHECK_DELAY": "0.05",
            }
        )
        environment.pop("WAYLAND_DISPLAY", None)
        return environment

    def run_launcher(self, environment):
        return subprocess.run(
            [str(SCRIPT_PATH), str(self.workspace), str(CONFIG_PATH)],
            env=environment,
            text=True,
            capture_output=True,
            timeout=3,
            check=False,
        )

    def test_starts_rviz_with_config_and_records_log_and_live_pid(self):
        result = self.run_launcher(self.environment())

        self.assertEqual(0, result.returncode, result.stderr)
        self.assertEqual(["-d", str(CONFIG_PATH)], self.arguments_file.read_text().splitlines())
        log_path = self.workspace / "logs" / "competition_rviz.log"
        pid_path = self.workspace / "logs" / "competition_rviz.pid"
        self.assertTrue(log_path.exists())
        self.assertTrue(pid_path.exists())
        os.kill(int(pid_path.read_text().strip()), 0)
        self.assertIn("RViz 已启动", result.stdout)

    def test_disabled_rviz_does_not_invoke_the_program(self):
        environment = self.environment()
        environment["ENABLE_RVIZ"] = "false"

        result = self.run_launcher(environment)

        self.assertEqual(0, result.returncode, result.stderr)
        self.assertFalse(self.arguments_file.exists())
        self.assertFalse((self.workspace / "logs" / "competition_rviz.pid").exists())

    def test_missing_graphical_display_degrades_without_failure(self):
        environment = self.environment()
        environment.pop("DISPLAY")
        log_dir = self.workspace / "logs"
        log_dir.mkdir()
        stale_pid = log_dir / "competition_rviz.pid"
        stale_pid.write_text("999999\n", encoding="utf-8")

        result = self.run_launcher(environment)

        self.assertEqual(0, result.returncode, result.stderr)
        self.assertFalse(self.arguments_file.exists())
        self.assertFalse(stale_pid.exists())
        self.assertIn("图形显示环境", result.stderr)


if __name__ == "__main__":
    unittest.main()
