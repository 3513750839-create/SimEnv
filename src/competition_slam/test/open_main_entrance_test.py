#!/usr/bin/env python3

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import tempfile
import textwrap
import unittest


PACKAGE_DIR = Path(__file__).resolve().parents[1]
SCRIPT_PATH = PACKAGE_DIR / "scripts" / "open_main_entrance.sh"


class OpenMainEntranceTest(unittest.TestCase):
    def run_with_fake_rosservice(self, response: str) -> tuple[subprocess.CompletedProcess, str]:
        self.assertTrue(SCRIPT_PATH.exists(), "自动开门工具尚未实现")
        with tempfile.TemporaryDirectory() as temporary_directory:
            temporary_path = Path(temporary_directory)
            call_log = temporary_path / "calls.log"
            fake_rosservice = temporary_path / "rosservice"
            fake_rosservice.write_text(
                textwrap.dedent(
                    """\
                    #!/usr/bin/env bash
                    printf '%s\\n' "$*" >> "$CALL_LOG"
                    if [ "${1:-}" = "list" ]; then
                      printf '%s\\n' /set_door_state
                      exit 0
                    fi
                    if [ "${1:-}" = "call" ]; then
                      printf '%b\\n' "$FAKE_RESPONSE"
                      exit 0
                    fi
                    exit 2
                    """
                ),
                encoding="utf-8",
            )
            fake_rosservice.chmod(0o755)
            environment = os.environ.copy()
            environment["PATH"] = f"{temporary_path}:{environment['PATH']}"
            environment["CALL_LOG"] = str(call_log)
            environment["FAKE_RESPONSE"] = response
            environment["DOOR_CONTROL_CALL_TIMEOUT"] = "2"
            result = subprocess.run(
                ["bash", str(SCRIPT_PATH), "1"],
                capture_output=True,
                text=True,
                env=environment,
                timeout=5,
                check=False,
            )
            calls = call_log.read_text(encoding="utf-8") if call_log.exists() else ""
            return result, calls

    def test_opens_only_main_entrance_after_service_is_available(self):
        result, calls = self.run_with_fake_rosservice(
            'accepted: True\nstate: "open"\nmessage: "door opened"'
        )

        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("list", calls)
        self.assertIn(
            "call /set_door_state {door_id: 'main_entrance', open: true}", calls
        )
        self.assertNotIn("elevator_floor_", calls)
        self.assertIn("主入口门已自动打开", result.stdout)

    def test_fails_when_door_service_rejects_open_request(self):
        result, _ = self.run_with_fake_rosservice(
            'accepted: False\nstate: "closed"\nmessage: "rejected"'
        )

        self.assertNotEqual(0, result.returncode)
        self.assertIn("主入口门自动打开失败", result.stderr)


if __name__ == "__main__":
    unittest.main()
