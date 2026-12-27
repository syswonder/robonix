import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class BuildScriptTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="roboarm build ")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.trace = self.root / "trace"
        self.python = self.root / "selected-python"
        self.python.write_bytes(b'#!/usr/bin/env bash\nprintf "python %s\\n" "$*" >> "$TRACE_FILE"\nexit "$INSTALL_EXIT_CODE"\n')
        rbnx = self.root / "rbnx"
        rbnx.write_bytes(b'#!/usr/bin/env bash\nprintf "rbnx %s\\n" "$*" >> "$TRACE_FILE"\n')
        self.python.chmod(0o755)
        rbnx.chmod(0o755)
        self.env = dict(os.environ, RBNX_PACKAGE_ROOT=str(self.root), RBNX_CODEGEN_PYTHON=str(self.python), TRACE_FILE=str(self.trace), INSTALL_EXIT_CODE="0")
        self.env["PATH"] = str(self.root) + os.pathsep + self.env["PATH"]
        self.bash = shutil.which("bash")
        if os.name == "nt" and shutil.which("git"):
            git_bash = Path(shutil.which("git")).resolve().parents[1] / "bin/bash.exe"
            if git_bash.is_file():
                self.bash = str(git_bash)
        if self.bash is None:
            self.skipTest("bash is required")
        self.script = Path(__file__).resolve().parents[1] / "scripts/build.sh"

    def build(self):
        return subprocess.run([self.bash, str(self.script)], env=self.env, capture_output=True, text=True)

    def test_installs_package_requirements_before_codegen(self):
        result = self.build()
        self.assertEqual(result.returncode, 0, result.stderr)
        calls = self.trace.read_text().splitlines()
        self.assertEqual(calls[0], f"python -m pip install -r {self.root}/requirements.txt")
        self.assertEqual(len(calls), 3)
        self.assertTrue(all(call.startswith("rbnx codegen -p ") for call in calls[1:]))

    def test_install_failure_stops_build_before_codegen(self):
        self.env["INSTALL_EXIT_CODE"] = "17"
        result = self.build()
        self.assertEqual(result.returncode, 17)
        self.assertEqual(len(self.trace.read_text().splitlines()), 1)


if __name__ == "__main__":
    unittest.main()
