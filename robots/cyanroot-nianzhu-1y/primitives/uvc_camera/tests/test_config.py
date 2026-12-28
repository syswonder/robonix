"""Config defaults, validation and the rules table."""

from __future__ import annotations

import logging

import pytest

from uvc_camera.config import RULES, CameraConfig, ConfigError, load_config


def test_defaults_come_from_rules_table():
    cfg = load_config(None)
    for key, (default, _typ, _min, _help) in RULES.items():
        assert getattr(cfg, key) == default


def test_by_id_device_path_accepted():
    path = "/dev/v4l/by-id/usb-Generic_USB_Camera-video-index0"
    assert load_config({"device": path}).device == path


def test_int_given_as_float_is_accepted():
    assert load_config({"fps": 30.0}).fps == 30


@pytest.mark.parametrize(
    "raw, needle",
    [
        ({"width": 0}, "width"),
        ({"fps": 7.5}, "whole number"),
        ({"fps": True}, "number"),
        ({"idle_close_s": -1}, "idle_close_s"),
        ({"device": ""}, "device"),
        ({"backend": "gstreamer"}, "backend"),
    ],
)
def test_invalid_values_rejected(raw, needle):
    with pytest.raises(ConfigError, match=needle):
        load_config(raw)


def test_unknown_keys_warn_but_load(caplog):
    with caplog.at_level(logging.WARNING):
        cfg = load_config({"exposure": 3})
    assert isinstance(cfg, CameraConfig)
    assert "exposure" in caplog.text
