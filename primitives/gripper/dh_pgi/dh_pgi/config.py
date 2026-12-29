# SPDX-License-Identifier: MulanPSL-2.0
"""Installation permissions for one PGI line."""
from pathlib import Path

from pgi_hand.motion import PGISettings
from robonix_device_guard import check_arm_installation, trusted_json


class Installation:
    def __init__(self, settings):
        for key in ("operation_dir", "serial_port", "calibration_config"):
            path = settings.get(key)
            if not isinstance(path, str) or not Path(path).is_absolute():
                raise ValueError(f"{key} must be an absolute path")
        self.directory = Path(settings["operation_dir"])
        self.serial_port = settings["serial_port"]
        if not self.directory.is_dir():
            raise ValueError("Provide an existing operation directory")
        self.enabled = settings.get("motion_enabled", False)
        self.opening = settings.get("enable_opening", False)
        self.require_owner = settings.get("require_task_owner", True)
        if any(type(v) is not bool for v in (self.enabled, self.opening, self.require_owner)):
            raise ValueError("Motion, opening and task ownership settings must be booleans")
        self.path = settings["calibration_config"]
        config, self.digest = trusted_json(self.path)
        if not isinstance(config, dict):
            raise ValueError("Expected an installation object")
        expected = PGISettings.from_config(config)
        values = {key: settings.get(key, value) for key, value in vars(expected).items()}
        self.pgi = PGISettings(**values)
        independent = "motion_enabled" in config
        if self.enabled and independent and (self.require_owner or "motion" in config):
            raise ValueError("Use separate PGI and shared motion permissions")
        if ("gripper" in config or not independent) and self.pgi != expected:
            raise ValueError("PGI settings must agree with the installation gripper section")
        # Older installations have no explicit travel bound. Keep their commissioned limits.
        self.max_travel_raw = config.get("max_travel_raw", 1000 if self.require_owner else 20)
        if type(self.max_travel_raw) is not int or not 1 <= self.max_travel_raw <= 1000:
            raise ValueError("max_travel_raw must be an integer between 1 and 1000")
        if self.enabled and independent and config["motion_enabled"] is not True:
            raise ValueError("Independent PGI motion is not authorized")
        if self.enabled and not independent:
            check_arm_installation(config, motion_enabled=True)

    def check_motion(self):
        if not self.enabled:
            raise ValueError("PGI motion is disabled")
        if trusted_json(self.path)[1] != self.digest:
            raise ValueError("Installation changed. Reconfigure before sending a command")
