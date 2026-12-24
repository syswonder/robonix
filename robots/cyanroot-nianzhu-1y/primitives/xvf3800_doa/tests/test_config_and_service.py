# SPDX-License-Identifier: Apache-2.0
"""Config validation, response building, and package metadata consistency."""
from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path

import pytest

from xvf3800_doa import service
from xvf3800_doa.config import Config, parse_config
from xvf3800_doa.reader import FIELDS, empty_snapshot

ROOT = Path(__file__).resolve().parents[1]


def test_defaults():
    cfg = parse_config(None)
    assert cfg == Config()
    assert (cfg.beat_s, cfg.spread_window_s, cfg.median_window_s) == (0.15, 0.5, 2.0)
    assert cfg.azimuth_sign == 1 and cfg.calibrated is False and cfg.source == "xvf_host"


def test_values_are_coerced_and_unknown_keys_ignored():
    cfg = parse_config({"beat_s": "0.2", "azimuth_sign": -1.0, "zero_offset_deg": "12.5",
                        "xvf_host_path": " /opt/xmos/bin/xvf_host ", "other_tool": 1})
    assert cfg.beat_s == 0.2 and cfg.azimuth_sign == -1 and cfg.zero_offset_deg == 12.5
    assert cfg.xvf_host_path == "/opt/xmos/bin/xvf_host" and cfg.calibrated is True


@pytest.mark.parametrize("raw, key", [
    ({"beat_s": 0.01}, "beat_s"),
    ({"beat_s": "fast"}, "beat_s"),
    ({"median_window_s": 6.0}, "median_window_s"),
    ({"spread_window_s": 0.0}, "spread_window_s"),
    ({"azimuth_sign": 2}, "azimuth_sign"),
    ({"zero_offset_deg": float("nan")}, "zero_offset_deg"),
    ({"source": "usb"}, "source"),
    ({"xvf_host_path": "  "}, "xvf_host_path"),
])
def test_bad_values_name_the_key(raw, key):
    with pytest.raises(ValueError, match=key):
        parse_config(raw)


@dataclass
class _Resp:  # stands in for the generated GetDirection_Response
    ok: bool
    detail: str
    json: str


def test_response_without_reading():
    resp = service.build_response(empty_snapshot(None), _Resp)
    assert resp.ok is False and resp.detail == "no reading yet"
    assert list(json.loads(resp.json)) == list(FIELDS)


def test_response_reports_unavailable():
    resp = service.build_response(empty_snapshot("xvf_host not found or not executable: x"), _Resp)
    assert resp.ok is False and resp.detail.startswith("xvf_host not found")
    assert json.loads(resp.json)["unavailable"] == resp.detail


def test_provider_lifecycle_with_fake_source():
    p = service.Provider()
    assert p.snapshot()["unavailable"] == "provider not initialised"
    assert "beat_s" in p.init({"beat_s": 0})
    assert p.init({"source": "fake_fixed", "fake_azimuth_deg": -45.0}) is None
    p.reader.run_once()
    resp = service.build_response(p.snapshot(), _Resp)
    body = json.loads(resp.json)
    assert resp.ok is True and resp.detail == ""
    assert body["bearing_deg"] == -45.0 and body["azimuth_raw_deg"] == 315.0
    p.deactivate()


def test_contract_and_idl_match_the_code():
    toml_path = ROOT / "capabilities/primitive/xvf3800_doa/get_direction.v1.toml"
    text = toml_path.read_text()

    def value(key):  # flat `key = "value"` lines; no TOML library needed on 3.10
        return re.search(rf'^{key}\s*=\s*"([^"]+)"', text, re.M).group(1)

    assert value("id") == service.CONTRACT_ID
    assert value("type") == "rpc"
    idl = ROOT / "capabilities/lib" / value("idl")
    fields = [ln.split()[:2] for ln in idl.read_text().split("---")[1].splitlines()
              if ln.strip() and not ln.lstrip().startswith("#")]
    assert fields == [["bool", "ok"], ["string", "detail"], ["string", "json"]]


def test_manifest_declares_only_the_card_contract():
    text = (ROOT / "package_manifest.yaml").read_text()
    for key in ("manifestVersion:", "name:", "version:", "description:", "license:", "start:"):
        assert re.search(rf"^\s*{key}", text, re.M), key
    assert re.findall(r"^\s*-\s*name:\s*(\S+)", text, re.M) == [service.CONTRACT_ID]
    assert "driver" not in text
    assert re.search(r"^\s*name:\s*robonix\.primitive\.xmos\.xvf3800\.doa\s*$", text, re.M)
    assert re.search(r"^\s*-\s*.+ <[^@\s]+@[^>\s]+>\s*$", text, re.M)  # Name <email>


def test_readme_documents_every_field():
    readme = (ROOT / "README.md").read_text()
    for field in FIELDS:
        assert f"`{field}`" in readme, field
