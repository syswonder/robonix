"""Helpers shared by the conformance tests.

Reads the contract table (section 1) and the configuration table (section 4)
straight from spec/BEHAVIOR.md, so each rule lives in one place.
"""

import math
import re
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SPEC = REPO_ROOT / "spec" / "BEHAVIOR.md"
MANIFEST = REPO_ROOT / "package_manifest.yaml"

EPS = 1e-6


def _section(number):
    text = SPEC.read_text(encoding="utf-8")
    match = re.search(rf"^## {number} .*?(?=^## |\Z)", text, re.M | re.S)
    assert match, f"section {number} missing from {SPEC.name}"
    return match.group(0)


def spec_contracts():
    """{contract_id: mode} from section 1."""
    rows = re.findall(r"^\|\s*`(robonix/[^`]+)`\s*\|\s*(\w+)\s*\|$", _section(1), re.M)
    return dict(rows)


def _parse_default(cell):
    cell = cell.strip()
    if cell == "null":
        return None
    if cell.startswith("`"):
        return cell.strip("`").strip('"')
    return float(cell)


def spec_defaults():
    """{key: default} from section 4."""
    rows = re.findall(r"^\|\s*`(\w+)`\s*\|\s*([^|]+?)\s*\|", _section(4), re.M)
    return {key: _parse_default(value) for key, value in rows}


def close(a, b, tol=EPS):
    return abs(a - b) <= tol


def wrap_angle(a):
    """Angle in (-pi, pi]."""
    a = math.fmod(a + math.pi, 2 * math.pi)
    if a <= 0:
        a += 2 * math.pi
    return a - math.pi


def moving(velocity):
    return any(abs(v) > EPS for v in velocity)


def entries_after(chassis, count):
    """Velocity log entries appended after the log had `count` entries."""
    return chassis.velocity_log()[count:]
