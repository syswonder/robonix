"""Tests for tools/leakscan.py.

Leaky samples are assembled at run time so this file never matches the
scanner's own rules when the repository history is scanned.
"""

import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "leakscan.py"
WORD = "zorb" + "lax"
PRIVATE_IP = "192." + "168.7.9"
CJK = chr(0x4E2D) + chr(0x6587)
KEY = "-" * 5 + "BEGIN RSA PRIVATE KEY" + "-" * 5
SECRET = "sk-" + "A1b2C3d4" * 4


def run(repo, denylist, *extra):
    cmd = [sys.executable, str(SCRIPT), "--repo", str(repo)]
    if denylist is not None:
        cmd += ["--denylist", str(denylist)]
    proc = subprocess.run(cmd + list(extra), capture_output=True, text=True)
    return proc.returncode, proc.stdout + proc.stderr


def git(repo, *args):
    subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path):
    path = tmp_path / "repo"
    path.mkdir()
    git(path, "init", "-q", "-b", "main")
    git(path, "config", "user.name", "Neutral Maintainer")
    git(path, "config", "user.email", "maintainer@example.invalid")
    (path / "README.md").write_text("A clean file.\n")
    git(path, "add", "-A")
    git(path, "commit", "-q", "-m", "Initial commit")
    return path


@pytest.fixture
def denylist(tmp_path):
    path = tmp_path / "denylist.txt"
    path.write_text(f"# comment\n\n{WORD}\nre:secret[_-]?robot\n")
    return path


def commit(repo, name, text, message="Add file"):
    target = repo / name
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text, encoding="utf-8")
    git(repo, "add", "-A")
    git(repo, "commit", "-q", "-m", message)


def test_clean_repository_passes(repo, denylist):
    code, out = run(repo, denylist)
    assert code == 0, out
    assert "0 findings" in out


def test_missing_denylist_is_an_error(repo, tmp_path):
    assert run(repo, None)[0] == 2
    assert run(repo, tmp_path / "absent.txt")[0] == 2


def test_denylist_inside_repo_is_an_error(repo):
    inside = repo / "words.txt"
    inside.write_text(WORD + "\n")
    assert run(repo, inside)[0] == 2


def test_not_a_repository_is_an_error(tmp_path, denylist):
    assert run(tmp_path, denylist)[0] == 2


@pytest.mark.parametrize(
    "text, rule",
    [
        (f"name = {WORD.upper()}\n", "denylist entry 1"),
        ("the Secret-Robot plan\n", "denylist entry 2"),
        (f"host {PRIVATE_IP}\n", "private-ipv4"),
        (f"note {CJK}\n", "cjk-character"),
        (KEY + "\n", "private-key"),
        (f"token {SECRET}\n", "sk-api-key"),
        ("see D" + "123 for why\n", "internal-record-id"),
        ("quote 2026" + "1117-042\n", "internal-quote-id"),
        ("ssh robot-host" + ".local\n", "mdns-hostname"),
    ],
)
def test_tree_rules(repo, denylist, text, rule):
    (repo / "notes.txt").write_text(text, encoding="utf-8")
    code, out = run(repo, denylist)
    assert code == 1
    assert f"tree notes.txt:1: {rule}" in out


def test_findings_do_not_echo_matched_text(repo, denylist):
    (repo / "notes.txt").write_text(f"{WORD} {SECRET}\n")
    code, out = run(repo, denylist)
    assert code == 1
    assert WORD not in out.lower() and SECRET not in out


def test_safe_lookalikes_pass(repo, denylist):
    commit(repo, "ok.py", "import threading\nstore = threading.local()\n"
                          "addr = '127.0.0.1'\nhome = '~/.local/share'\n")
    assert run(repo, denylist)[0] == 0


def test_deleted_file_still_found_in_history(repo, denylist):
    commit(repo, "config/net.yaml", f"host: {PRIVATE_IP}\n")
    (repo / "config" / "net.yaml").unlink()
    git(repo, "commit", "-q", "-am", "Remove file")
    code, out = run(repo, denylist)
    assert code == 1
    assert "config/net.yaml:1: private-ipv4" in out and "history" in out


def test_commit_message_and_identity(repo, denylist):
    git(repo, "commit", "-q", "--allow-empty", "-m", f"Fix for {WORD}")
    git(repo, "-c", f"user.name={WORD} Person", "commit", "-q", "--allow-empty", "-m", "x")
    code, out = run(repo, denylist)
    assert code == 1
    assert "message:1: denylist entry 1" in out
    assert "author:1: denylist entry 1" in out


def test_forbidden_file_types_and_paths(repo, denylist):
    commit(repo, "maps/site.stcm", "binary-ish\n")
    commit(repo, f"docs/{WORD}.md", "fine\n")
    (repo / "run.log").write_text("ok\n")
    code, out = run(repo, denylist)
    assert code == 1
    assert "maps/site.stcm: forbidden file type" in out
    assert "tree run.log: forbidden file type" in out
    assert "path: denylist entry 1" in out


def test_binary_content_is_skipped(repo, denylist):
    (repo / "blob.bin").write_bytes(b"\0" + CJK.encode())
    assert run(repo, denylist)[0] == 0


def test_denylist_from_environment(repo, denylist, monkeypatch):
    monkeypatch.setenv("LEAKSCAN_DENYLIST", str(denylist))
    assert run(repo, None)[0] == 0
