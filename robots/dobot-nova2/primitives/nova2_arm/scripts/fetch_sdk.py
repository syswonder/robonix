#!/usr/bin/env python3
"""Install pinned official Dobot SDK modules outside the source tree."""
from pathlib import Path
import hashlib
import os
import tempfile
from urllib.request import urlopen


def main():
    package = Path(__file__).resolve().parents[1]
    destination = package / 'rbnx-build/sdk'
    destination.mkdir(parents=True, exist_ok=True)
    sources = [
        ('dobot_api.py', 'https://raw.githubusercontent.com/Dobot-Arm/TCP-IP-Python-V4/805247ae5688caeedacd9eb7846c94c76322513e/dobot_api.py', '05b738105acd5f2deb503f0192c294088417f48074391c8feb8934f7bf33be8e'),  # Public SDK SHA-256 checksum. gitleaks:allow
        ('dobot_api_v3.py', 'https://raw.githubusercontent.com/Dobot-Arm/TCP-IP-Python-V3/7fb060c9ad88332ec6fe8e768d72551c65af24f8/dobot_api.py', '50f29612844705deba90889762f044d5b0c62fb13356bd39c27edab3cbebba8b'),  # Public SDK SHA-256 checksum. gitleaks:allow
    ]
    for license_file in (package / "licenses").iterdir():
        (destination / license_file.name).write_bytes(license_file.read_bytes())
    for name, url, expected in sources:
        cached = destination / (name + '.upstream')
        if not cached.is_file() or hashlib.sha256(cached.read_bytes()).hexdigest() != expected:
            with urlopen(url, timeout=60) as response:
                content = response.read()
            if hashlib.sha256(content).hexdigest() != expected:
                raise RuntimeError('SDK SHA-256 mismatch: ' + name)
            cached.write_bytes(content)
        text = cached.read_text()
        if name == 'dobot_api_v3.py':
            text = text.replace('from tkinter import Text, END', 'from typing import Any as Text\nEND = "end"')
        fd, temporary = tempfile.mkstemp(prefix=name, dir=destination)
        try:
            with os.fdopen(fd, 'w') as output:
                output.write(text)
            os.replace(temporary, destination / name)
        finally:
            Path(temporary).unlink(missing_ok=True)


if __name__ == '__main__':
    main()
