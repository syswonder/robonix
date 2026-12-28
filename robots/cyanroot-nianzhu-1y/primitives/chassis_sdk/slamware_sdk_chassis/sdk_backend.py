"""Backend over the vendor C++ SDK, through the native/glue.cpp binding.

Value conversions live here so they are testable without the SDK:
raw 8-bit map cells (0 unknown, 1-127 free, 128-255 occupied) to occupancy
values, action states to navigation results, speeds to the SDK's speed ratio.
"""

import os
import tempfile

from .backend import (NAV_FAILED, NAV_RUNNING, NAV_SUCCESS, Backend, BackendError,
                      Grid, HealthSample, ImuSample, Odometry)

MAX_SPEED_PARAM = "base.max_moving_speed"
MIN_SPEED_RATIO = 0.05


def occupancy(raw):
    """Raw vendor cell (0..255) to an OccupancyGrid value."""
    if raw == 0:
        return -1
    return 0 if raw <= 127 else 100


def _load_binding():
    try:
        import _slamware_sdk
    except ImportError as exc:
        raise BackendError("the C++ SDK binding is not built; run scripts/build.sh with "
                           "SLAMWARE_SDK_DIR set, or use backend: fake") from exc
    return _slamware_sdk


class SdkBackend(Backend):
    def __init__(self, binding=None):
        self._binding = binding
        self._sdk = None
        self._goal = None
        self._configured_ceiling = None

    def _call(self, name, *args):
        if self._sdk is None:
            raise BackendError("not connected")
        try:
            return getattr(self._sdk, name)(*args)
        except BackendError:
            raise
        except Exception as exc:  # noqa: BLE001 - SDK errors arrive as RuntimeError
            raise BackendError(f"{name}: {exc}") from exc

    # -- connection --------------------------------------------------------

    def connect(self, config):
        host = config.get("sdk_host") or ""
        if not host:
            raise BackendError("sdk_host is not set")
        binding = self._binding or _load_binding()
        sdk = binding.Platform()
        try:
            sdk.connect(host, int(config["sdk_port"]),
                        int(config["sdk_connect_timeout_sec"] * 1000))
        except Exception as exc:  # noqa: BLE001
            raise BackendError(f"cannot connect to {host}:{int(config['sdk_port'])}: {exc}") from exc
        self._sdk = sdk
        self._configured_ceiling = config.get("nav_max_linear_mps")

    def disconnect(self):
        if self._sdk is not None:
            try:
                self._sdk.disconnect()
            except Exception:  # noqa: BLE001
                pass
            self._sdk = None

    # -- motion ------------------------------------------------------------

    def set_velocity(self, linear_x, angular_z):
        self._call("set_velocity", float(linear_x), float(angular_z))

    def stop(self):
        self._call("stop")

    def estop_engaged(self):
        return bool(self._call("emergency_stop"))

    # -- sensors -----------------------------------------------------------

    def odometry(self):
        x, y, yaw, vx, vy, wz = self._call("odometry")
        return Odometry(x, y, yaw, vx, vy, wz)

    def scan_points(self):
        return list(self._call("laser_points"))

    def imu(self):
        sample = self._call("imu")
        if sample is None:
            raise BackendError("the base reports no IMU data")
        return ImuSample(tuple(sample[:3]), tuple(sample[3:]))

    def health(self):
        h = self._call("health")
        faults = [f"code_{code:08x}" for code in h["error_codes"]]
        percent = h["battery_percent"]
        return HealthSample(battery_percent=percent if 0 <= percent <= 100 else None,
                            charging=bool(h["charging"]), estop=bool(h["estop"]),
                            faults=faults)

    # -- navigation --------------------------------------------------------

    def nav_max_speed(self):
        try:
            value = float(self._call("system_parameter", MAX_SPEED_PARAM))
        except (BackendError, ValueError):
            return None
        return value if value > 0 else None

    def _ratio(self, speed_mps):
        # The SDK takes a fraction of the base's own maximum. When the base
        # does not report one, the configured ceiling is the reference; if it
        # is above the real maximum the base only drives slower.
        ceiling = self.nav_max_speed() or self._configured_ceiling
        if ceiling is None:
            raise BackendError("no maximum speed: the base reports none and "
                               "nav_max_linear_mps is not set")
        return min(1.0, max(MIN_SPEED_RATIO, speed_mps / ceiling))

    def nav_start(self, x, y, yaw, speed_mps):
        self._call("nav_start", float(x), float(y), float(yaw), self._ratio(speed_mps))
        self._goal = (x, y, yaw)

    def nav_set_speed(self, speed_mps):
        # The SDK fixes the speed per goal: re-issue the same goal.
        if self._goal is not None:
            self._call("nav_start", *map(float, self._goal), self._ratio(speed_mps))

    def nav_poll(self):
        status = self._call("nav_status")
        if status == "running":
            return NAV_RUNNING
        self._goal = None
        return NAV_SUCCESS if status == "success" else NAV_FAILED

    def nav_cancel(self):
        self._goal = None
        self._call("nav_cancel")

    # -- map ---------------------------------------------------------------

    def map_pose(self):
        return tuple(self._call("map_pose"))

    def map_grid(self):
        resolution, width, height, origin_x, origin_y, cells = self._call("grid")
        return Grid(float(resolution), int(width), int(height), float(origin_x),
                    float(origin_y), [occupancy(c) for c in bytes(cells)])

    def map_export(self):
        fd, path = tempfile.mkstemp(suffix=".map")
        os.close(fd)
        try:
            self._call("export_map", path)
            with open(path, "rb") as handle:
                return handle.read()
        finally:
            os.unlink(path)

    def map_import(self, artifact):
        fd, path = tempfile.mkstemp(suffix=".map")
        try:
            with os.fdopen(fd, "wb") as handle:
                handle.write(artifact)
            self._call("import_map", path)
        finally:
            os.unlink(path)

    def map_mode(self):
        return "mapping" if self._call("mapping") else "localization"

    def map_set_mode(self, mode):
        self._call("set_mapping", mode == "mapping")

    def map_set_pose(self, x, y, theta, cov_xy, cov_theta):
        self._call("set_pose", float(x), float(y), float(theta))

    def map_reset(self):
        self._call("clear_map")
