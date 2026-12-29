# SPDX-License-Identifier: MulanPSL-2.0
import importlib.metadata
import os
from pathlib import Path
import subprocess
import sys


def test_arm_support_imports_without_camera_or_serial_extras():
    assert importlib.metadata.version("nova5-support") == "0.2.0"
    # Check a fresh process before the test fixtures substitute the SDK.
    subprocess.run(
        [sys.executable, "-IB", "-c",
         "import handeye.robot, sys; assert not {'cv2', 'serial', 'pyorbbecsdk'} & sys.modules.keys()"],
        check=True,
    )


def checkout_support(tmp_path, **variables):
    env = os.environ.copy()
    env.pop("NOVA5_SUPPORT_SOURCE", None)
    env.update(UV_OFFLINE="1", XDG_CACHE_HOME=str(tmp_path / "cache"),
               GIT_ALLOW_PROTOCOL="file", **variables)
    script = Path(__file__).resolve().parents[3] / "_shared/checkout_support.sh"
    return subprocess.run(["bash", str(script), str(tmp_path)], env=env,
                          capture_output=True, text=True, timeout=10)


def test_support_requires_offline_cache_or_explicit_checkout(tmp_path):
    result = checkout_support(tmp_path)
    assert result.returncode != 0
    assert "No cached nova5-support" in result.stderr
    assert not (tmp_path / "nova5-support").exists()


def test_support_rejects_changed_tree_without_staging_user_files(tmp_path):
    source = tmp_path / "checkout"
    subprocess.run(["git", "init", "-q", str(source)], check=True)
    (source / "pyproject.toml").write_text('[project]\nname = "nova5-support"\nversion = "0.2.0"\n')
    index = source / ".git/index"
    result = checkout_support(tmp_path, NOVA5_SUPPORT_SOURCE=str(source), GIT_INDEX_FILE=str(index))
    assert result.returncode != 0
    assert "Unexpected nova5-support tree" in result.stderr
    assert not index.exists()
    assert not (tmp_path / "nova5-support").exists()
