"""Shared, private storage. No site data or generated manifests go into the checkout."""

import os
import re
from pathlib import Path


def home():
    default = Path.home() / ".local/share/robonix/go2-indoor"
    return Path(os.environ.get("GO2_INDOOR_HOME") or default).expanduser().resolve()


def map_id(value):
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", value):
        raise ValueError("Use a map ID, e.g. floor1 (letters, digits, dots, '_' and '-')")
    return value
