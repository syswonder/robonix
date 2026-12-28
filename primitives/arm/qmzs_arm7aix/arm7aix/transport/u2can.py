# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import ctypes
import errno
import math
import os
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Mapping, Sequence

if sys.platform.startswith("linux"):
    import fcntl
    import select
else:  # pragma: no cover - Linux U2CAN backend only
    fcntl = None
    select = None

try:
    import serial
    from serial.tools import list_ports
except ImportError as exc:  # pragma: no cover - missing dependency is reported on connect
    serial = None
    list_ports = None
    _SERIAL_IMPORT_ERROR = exc
else:
    _SERIAL_IMPORT_ERROR = None

from ..errors import CommunicationError, ConnectionError, StateError
from ..hardware.controller import raise_windows_control_priority
from ..motor.damiao import MotorJointMap


U2CAN_TX_FRAME_TEMPLATE = bytes(
    [0x55, 0xAA, 0x1E, 0x03, 0x01]
    + [0x00] * 3
    + [0x0A]
    + [0x00] * 9
    + [0x08, 0x00, 0x00]
    + [0x00] * 8
    + [0x00]
)
U2CAN_RX_FRAME_LENGTH = 16
PARAM_CAN_ID = 0x7FF
CMD_CLEAR_ERROR = 0xFB
CMD_ENABLE = 0xFC
CMD_DISABLE = 0xFD
POS_VEL_MODE_OFFSET = 0x100
MODE_MIT = "MIT"
MODE_POS_VEL = "POS_VEL"
MODE_NAMES = {
    1: MODE_MIT,
    2: MODE_POS_VEL,
    3: "VEL",
    4: "TORQUE_POS",
    5: "POS_VEL_CSP",
    6: "VEL_CSP",
    7: "TORQUE_CSP",
}


def is_reported_unknown_motor_mode(mode: str | None) -> bool:
    """Return whether the mode is a numeric mode code reported by the device but not recognized by the SDK."""
    prefix = "UNKNOWN("
    if (
        not isinstance(mode, str)
        or not mode.startswith(prefix)
        or not mode.endswith(")")
    ):
        return False
    try:
        return int(mode[len(prefix):-1]) >= 0
    except ValueError:
        return False


def available_serial_ports() -> list[str]:
    """Return serial port names such as COM4 or /dev/ttyACM0."""
    if list_ports is None:
        return []
    return sorted(port.device for port in list_ports.comports())


def _float_to_uint(value: float, lower: float, upper: float, bits: int) -> int:
    value = min(max(float(value), float(lower)), float(upper))
    return int((value - lower) / (upper - lower) * ((1 << bits) - 1))


def _uint_to_float(value: int, lower: float, upper: float, bits: int) -> float:
    return float(value) / ((1 << bits) - 1) * (upper - lower) + lower


@dataclass
class _TxRequest:
    frame: bytes
    done: threading.Event = field(default_factory=threading.Event)
    error: Exception | None = None
    sent: bool = False
    stream: bool = False
    low_priority: bool = False
    mode: str | None = None
    motor_name: str | None = None
    task_version: int | None = None
    report_result: bool = False


_TX_QUEUE_CAPACITY = 64
_TX_BATCH_SIZE = 32
_ASYNC_LOW_LATENCY = 0x2000
_TIOCGSERIAL = 0x541E
_TIOCSSERIAL = 0x541F


class _LinuxSerialStruct(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int),
        ("line", ctypes.c_int),
        ("port", ctypes.c_uint),
        ("irq", ctypes.c_int),
        ("flags", ctypes.c_int),
        ("xmit_fifo_size", ctypes.c_int),
        ("custom_divisor", ctypes.c_int),
        ("baud_base", ctypes.c_int),
        ("close_delay", ctypes.c_ushort),
        ("io_type", ctypes.c_char),
        ("reserved_char", ctypes.c_char * 1),
        ("hub6", ctypes.c_int),
        ("closing_wait", ctypes.c_ushort),
        ("closing_wait2", ctypes.c_ushort),
        ("iomem_base", ctypes.c_void_p),
        ("iomem_reg_shift", ctypes.c_ushort),
        ("port_high", ctypes.c_uint),
        ("iomap_base", ctypes.c_ulong),
    ]


def _enable_linux_low_latency(fd: int) -> bool:
    """Best-effort match for litearmcore's ASYNC_LOW_LATENCY ioctl."""
    if fcntl is None:
        return False
    try:
        buffer = bytearray(ctypes.sizeof(_LinuxSerialStruct))
        fcntl.ioctl(fd, _TIOCGSERIAL, buffer, True)
        serial_info = _LinuxSerialStruct.from_buffer(buffer)
        serial_info.flags |= _ASYNC_LOW_LATENCY
        fcntl.ioctl(fd, _TIOCSSERIAL, buffer)
        return True
    except (OSError, ValueError):
        # CDC-ACM drivers commonly reject TIOCGSERIAL; litearmcore also treats
        # this ioctl as optional.
        return False


def _build_mit_payload(mapping: MotorJointMap, kp: float, kd: float, q: float, dq: float, tau: float) -> bytes:
    limits = mapping.protocol
    q_uint = _float_to_uint(q, -float(limits["q_max"]), float(limits["q_max"]), 16)
    dq_uint = _float_to_uint(dq, -float(limits["dq_max"]), float(limits["dq_max"]), 12)
    kp_uint = _float_to_uint(kp, 0.0, float(limits["kp_max"]), 12)
    kd_uint = _float_to_uint(kd, 0.0, float(limits["kd_max"]), 12)
    tau_uint = _float_to_uint(tau, -float(limits["tau_max"]), float(limits["tau_max"]), 12)
    return bytes((
        (q_uint >> 8) & 0xFF,
        q_uint & 0xFF,
        (dq_uint >> 4) & 0xFF,
        ((dq_uint & 0x0F) << 4) | ((kp_uint >> 8) & 0x0F),
        kp_uint & 0xFF,
        (kd_uint >> 4) & 0xFF,
        ((kd_uint & 0x0F) << 4) | ((tau_uint >> 8) & 0x0F),
        tau_uint & 0xFF,
    ))


class U2CanTransport:
    """Damiao U2CAN USB serial transport using the official 921600 8N1 framing."""

    def __init__(self, config_or_root, config_or_motor_maps, motor_maps: Sequence[MotorJointMap] | None = None):
        # Keep compatibility with the old internal call form (project_root, config, motor_maps)
        # while also supporting the simpler (config, motor_maps) form.
        if motor_maps is None:
            config = config_or_root
            motor_maps = config_or_motor_maps
        else:
            config = config_or_motor_maps
        if serial is None:
            raise ConnectionError(
                f"pyserial is required for U2CAN communication: {_SERIAL_IMPORT_ERROR}; "
                "install the project dependencies"
            )
        self.config = config
        self.motor_maps = tuple(motor_maps)
        self._serial = None
        self._explicitly_disabled = False
        self._enabled_motor_names: set[str] = set()
        self._disabled_motor_names: set[str] = set()
        # A new host process cannot tell which mode the firmware was in when the previous process exited.
        # Each enable flow explicitly selects and initializes the required mode.
        self._motor_modes = {mapping.name: None for mapping in self.motor_maps}
        self._mode_read_condition = threading.Condition()
        self._mode_read_pending: set[str] = set()
        self._mode_read_results: dict[str, int] = {}
        self._status_refresh_cursor = 0
        self._feedback_frame_counts = {mapping.name: 0 for mapping in self.motor_maps}
        self._feedback_sequences = {mapping.name: 0 for mapping in self.motor_maps}
        self._status_refresh_pending = {}
        self._status_refresh_last_request_at = {
            mapping.name: None for mapping in self.motor_maps
        }
        self._status_refresh_failures_by_joint = {
            mapping.name: 0 for mapping in self.motor_maps
        }
        self._status_refresh_consecutive_failures = {
            mapping.name: 0 for mapping in self.motor_maps
        }
        self._status_refresh_successes_by_joint = {
            mapping.name: 0 for mapping in self.motor_maps
        }
        self._status_refresh_requests = 0
        self._status_refresh_failures = 0
        self._status_refresh_busy_skips = 0
        self._status_refresh_last_joint = None
        self._status_refresh_last_at = None
        self._status_refresh_last_error = None
        self._closed = False
        self._rx_error: str | None = None
        self._status_refresh_error: str | None = None
        self._rx_buffer = bytearray()
        self._rx_bytes = 0
        self._rx_chunks = 0
        self._rx_last_chunk_at = None
        self._rx_max_chunk_interval_s = 0.0
        self._rx_last_loop_at = None
        self._rx_max_loop_interval_s = 0.0
        self._rx_valid_frames = 0
        self._rx_parse_errors = 0
        self._rx_discarded_bytes = 0
        self._rx_unrecognized_frames = 0
        self._rx_buffer_peak_bytes = 0
        self._serial_tx_frames = 0
        self._serial_tx_failures = 0
        self._serial_tx_last_at = None
        self._serial_tx_last_error = None
        self._serial_tx_max_write_s = 0.0
        self._serial_low_latency = False
        self._serial_fd: int | None = None
        self._tx_condition = threading.Condition()
        self._tx_queue: deque[_TxRequest] = deque()
        self._tx_queue_dropped = 0
        self._tx_queue_max_depth = 0
        self._tx_stop = threading.Event()
        self._tx_thread: threading.Thread | None = None
        self._tx_result_callback: Callable | None = None
        self._tx_task_current_callback: Callable | None = None
        self._bus_lock = threading.RLock()
        self._state_lock = threading.RLock()
        self._feedback_condition = threading.Condition(self._state_lock)
        self._rx_stop = threading.Event()
        self._rx_thread: threading.Thread | None = None
        self._status_stop = threading.Event()
        self._status_thread: threading.Thread | None = None
        self._feedback = {
            mapping.name: {
                # Match the cache of an uninitialized motor: age_s is infinite before feedback arrives,
                # so connect() does not latch a fault because of it.
                "position": 0.0,
                "velocity": 0.0,
                "torque": 0.0,
                "status": None,
                "enabled": None,
                "error": 0,
                "mos_temperature_c": None,
                "coil_temperature_c": None,
                "received_at": None,
            }
            for mapping in self.motor_maps
        }

        port_name = str(config["port"]).strip()
        if not port_name:
            raise ConnectionError("transport.port must select the U2CAN serial port")
        try:
            self._serial = serial.Serial(
                port=port_name,
                baudrate=int(config["serial_baudrate"]),
                bytesize=int(config["serial_data_bits"]),
                parity=str(config["serial_parity"]),
                stopbits=int(config["serial_stop_bits"]),
                timeout=float(config["read_timeout_s"]),
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
        except Exception as exc:
            self._serial = None
            raise ConnectionError(f"failed to open U2CAN serial port {port_name}: {exc}") from exc

        if sys.platform.startswith("linux"):
            try:
                fileno = getattr(self._serial, "fileno", None)
                if fileno is not None:
                    self._serial_fd = int(fileno())
                    flags = fcntl.fcntl(self._serial_fd, fcntl.F_GETFL)
                    fcntl.fcntl(
                        self._serial_fd,
                        fcntl.F_SETFL,
                        flags | os.O_NONBLOCK,
                    )
                    self._serial_low_latency = _enable_linux_low_latency(
                        self._serial_fd
                    )
            except (OSError, TypeError, ValueError) as exc:
                try:
                    self._serial.close()
                finally:
                    self._serial = None
                raise ConnectionError(
                    f"failed to prepare nonblocking U2CAN serial port {port_name}: {exc}"
                ) from exc

        self._tx_thread = threading.Thread(
            target=self._transmit_loop,
            name="arm7aix-u2can-tx",
            daemon=True,
        )
        self._tx_thread.start()
        self._rx_thread = threading.Thread(target=self._receive_loop, name="arm7aix-u2can-rx", daemon=True)
        self._rx_thread.start()
        self._status_thread = threading.Thread(
            target=self._status_refresh_loop,
            name="arm7aix-u2can-status-tx",
            daemon=True,
        )
        self._status_thread.start()

    @property
    def connected(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, "is_open", False)) and not self._closed

    @property
    def async_stream_tx(self) -> bool:
        """Whether trajectory frames use the Linux nonblocking TX path."""
        return self._serial_fd is not None

    @property
    def explicitly_disabled(self) -> bool:
        return self._explicitly_disabled

    def _select_motors(self, motor_names=None):
        if motor_names is None:
            return self.motor_maps
        requested = set(motor_names)
        unknown = requested - {mapping.name for mapping in self.motor_maps}
        if unknown:
            raise StateError(f"unknown joints: {sorted(unknown)}")
        return tuple(mapping for mapping in self.motor_maps if mapping.name in requested)

    def set_tx_callbacks(self, result_callback=None, task_current_callback=None):
        """Install optional callbacks used by asynchronous trajectory frames."""
        with self._state_lock:
            self._tx_result_callback = result_callback
            self._tx_task_current_callback = task_current_callback

    def _build_tx_frame(self, can_id: int, payload: bytes) -> bytes:
        if not 0 <= int(can_id) <= PARAM_CAN_ID or len(payload) > 8:
            raise ValueError("U2CAN supports standard 11-bit CAN frames with at most 8 data bytes")
        frame = bytearray(U2CAN_TX_FRAME_TEMPLATE)
        frame[13] = int(can_id) & 0xFF
        frame[14] = (int(can_id) >> 8) & 0xFF
        frame[21:29] = bytes(payload).ljust(8, b"\x00")
        return bytes(frame)

    def _enqueue_tx_request(self, request: _TxRequest) -> bool:
        with self._tx_condition:
            while len(self._tx_queue) >= _TX_QUEUE_CAPACITY:
                if self._closed or self._tx_stop.is_set():
                    raise StateError("U2CAN serial transport is closing")
                if request.low_priority:
                    self._tx_queue_dropped += 1
                    return False

                replace_index = next(
                    (index for index, queued in enumerate(self._tx_queue) if queued.stream),
                    None,
                )
                if replace_index is None and request.stream:
                    replace_index = next(
                        (
                            index for index, queued in enumerate(self._tx_queue)
                            if queued.low_priority
                        ),
                        None,
                    )
                if replace_index is not None:
                    dropped = self._tx_queue[replace_index]
                    del self._tx_queue[replace_index]
                    dropped.sent = False
                    dropped.done.set()
                    self._tx_queue_dropped += 1
                    break

                self._tx_condition.wait()

            if self._closed or self._tx_stop.is_set():
                raise StateError("U2CAN serial transport is closing")
            self._tx_queue.append(request)
            self._tx_queue_max_depth = max(
                self._tx_queue_max_depth,
                len(self._tx_queue),
            )
            self._tx_condition.notify_all()
            return True

    def cancel_pending_stream_commands(self):
        """Discard queued setpoints after a stop, fault, or task replacement."""
        with self._tx_condition:
            kept = deque()
            cancelled = []
            for request in self._tx_queue:
                if request.stream:
                    cancelled.append(request)
                else:
                    kept.append(request)
            self._tx_queue = kept
            self._tx_queue_dropped += len(cancelled)
            self._tx_condition.notify_all()
        for request in cancelled:
            self._complete_tx_request(request, sent=False)

    def _send_frame(
        self,
        can_id: int,
        payload: bytes,
        *,
        wait: bool = True,
        stream: bool = False,
        low_priority: bool = False,
        mode: str | None = None,
        motor_name: str | None = None,
        task_version: int | None = None,
        report_result: bool = False,
    ) -> bool:
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        request = _TxRequest(
            frame=self._build_tx_frame(can_id, payload),
            stream=bool(stream),
            low_priority=bool(low_priority),
            mode=mode,
            motor_name=motor_name,
            task_version=task_version,
            report_result=bool(report_result),
        )
        if not self._enqueue_tx_request(request):
            return False
        if not wait:
            return True
        request.done.wait()
        if request.error is not None:
            raise request.error
        return request.sent

    def _write_serial_frame(self, frame: bytes) -> int:
        """Write one frame, retrying partial writes and Linux EAGAIN like litearmcore."""
        port = self._serial
        if port is None or not self.connected:
            raise StateError("U2CAN serial transport is not connected")

        if self._serial_fd is None or select is None:
            return int(port.write(frame))

        poller = select.poll()
        poller.register(
            self._serial_fd,
            select.POLLOUT | select.POLLERR | select.POLLHUP | select.POLLNVAL,
        )

        def wait_until_writable():
            while True:
                try:
                    events = poller.poll(5)
                    break
                except OSError as exc:
                    if exc.errno == errno.EINTR:
                        continue
                    raise
            if any(
                event & (select.POLLERR | select.POLLHUP | select.POLLNVAL)
                for _, event in events
            ):
                raise OSError(errno.EIO, "U2CAN serial device reported a poll error")

        offset = 0
        while offset < len(frame):
            if self._tx_stop.is_set():
                raise StateError("U2CAN serial transport is closing")
            try:
                written = os.write(self._serial_fd, frame[offset:])
            except OSError as exc:
                if exc.errno == errno.EINTR:
                    continue
                if exc.errno not in {errno.EAGAIN, errno.EWOULDBLOCK}:
                    raise
                try:
                    wait_until_writable()
                except OSError as poll_exc:
                    raise poll_exc from exc
                continue
            if written == 0:
                wait_until_writable()
                continue
            offset += written
        return offset

    def _complete_tx_request(self, request: _TxRequest, *, sent=False, error=None):
        request.sent = bool(sent)
        request.error = error
        request.done.set()

    def _notify_tx_result(self, request: _TxRequest, completed_at, error=None):
        if not request.report_result:
            return
        with self._state_lock:
            callback = self._tx_result_callback
        if callback is None:
            return
        try:
            callback(
                request.mode,
                request.motor_name,
                error is None,
                completed_at,
                error,
            )
        except Exception:
            pass

    def _request_task_is_current(self, request: _TxRequest) -> bool:
        if request.task_version is None:
            return True
        with self._state_lock:
            callback = self._tx_task_current_callback
        if callback is None:
            return True
        try:
            return bool(callback(request.task_version))
        except Exception:
            return False

    def _record_tx_success(self, write_started):
        completed_at = time.monotonic()
        with self._state_lock:
            self._serial_tx_frames += 1
            self._serial_tx_last_at = completed_at
            self._serial_tx_last_error = None
            self._serial_tx_max_write_s = max(
                self._serial_tx_max_write_s,
                completed_at - write_started,
            )
        return completed_at

    def _transmit_loop(self):
        """Dedicated U2CAN TX queue worker; stream frames may replace stale queued frames."""
        while True:
            batch = []
            batch_successes = []
            with self._tx_condition:
                while not self._tx_queue and not self._tx_stop.is_set():
                    self._tx_condition.wait()
                if self._tx_stop.is_set():
                    break
                batch.append(self._tx_queue.popleft())
                while self._tx_queue and len(batch) < _TX_BATCH_SIZE:
                    batch.append(self._tx_queue.popleft())
                self._tx_condition.notify_all()

            for index, request in enumerate(batch):
                if self._tx_stop.is_set():
                    self._complete_tx_request(
                        request,
                        error=StateError("U2CAN serial transport is closing"),
                    )
                    for pending in batch[index + 1:]:
                        self._complete_tx_request(
                            pending,
                            error=StateError("U2CAN serial transport is closing"),
                        )
                    break
                if not self._request_task_is_current(request):
                    self._complete_tx_request(request, sent=False)
                    continue

                write_started = time.monotonic()
                try:
                    written = self._write_serial_frame(request.frame)
                    if written != len(request.frame):
                        raise CommunicationError(
                            f"incomplete write ({written}/{len(request.frame)} bytes)"
                        )
                except Exception as exc:
                    if self._tx_stop.is_set() or self._closed:
                        closing_error = StateError("U2CAN serial transport is closing")
                        self._complete_tx_request(request, error=closing_error)
                        for pending in batch[index + 1:]:
                            self._complete_tx_request(pending, error=closing_error)
                        break
                    error = CommunicationError(f"U2CAN serial write failed: {exc}")
                    with self._state_lock:
                        self._serial_tx_failures += 1
                        self._serial_tx_last_error = str(exc)
                    self._complete_tx_request(request, error=error)
                    self._notify_tx_result(request, time.monotonic(), error)
                    for pending in batch[index + 1:]:
                        self._complete_tx_request(pending, error=error)
                        self._notify_tx_result(pending, time.monotonic(), error)
                    break

                completed_at = self._record_tx_success(write_started)
                batch_successes.append((request, completed_at))

            for request, completed_at in batch_successes:
                self._complete_tx_request(request, sent=True)
                self._notify_tx_result(request, completed_at)

        closing_error = StateError("U2CAN serial transport is closing")
        with self._tx_condition:
            pending_requests = tuple(self._tx_queue)
            self._tx_queue.clear()
            self._tx_condition.notify_all()
        for request in pending_requests:
            self._complete_tx_request(request, error=closing_error)

    def _try_send_status_frame(self, can_id: int, payload: bytes) -> bool:
        """Send one low-priority status query when the bus is idle without blocking motion command transmission."""
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        if not self._bus_lock.acquire(blocking=False):
            with self._state_lock:
                self._status_refresh_busy_skips += 1
            return False
        try:
            if not self.connected:
                raise StateError("U2CAN serial transport is not connected")
            return self._send_frame(
                can_id,
                payload,
                wait=False,
                low_priority=True,
            )
        finally:
            self._bus_lock.release()

    @staticmethod
    def _mode_can_id(mapping: MotorJointMap, mode: str | None) -> int:
        return mapping.can_id + (POS_VEL_MODE_OFFSET if mode == MODE_POS_VEL else 0)

    def motor_mode(self, motor_name: str) -> str | None:
        if motor_name not in self._motor_modes:
            raise StateError(f"unknown joint {motor_name}")
        with self._state_lock:
            return self._motor_modes[motor_name]

    def mode_summary(self) -> str:
        with self._state_lock:
            modes = set(self._motor_modes.values())
        if not modes or modes == {None}:
            return "UNKNOWN"
        if len(modes) != 1 or None in modes:
            return "MIXED"
        return next(iter(modes))

    def read_motor_modes(self, motor_names=None, timeout_s: float = 1.0) -> dict[str, str]:
        """Read CTRL_MODE (RID 10) from the selected motors online and update the mode cache."""
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        selected = self._select_motors(motor_names)
        if not selected:
            return {}
        timeout = float(timeout_s)
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError("motor mode read timeout must be a positive finite number")

        names = {mapping.name for mapping in selected}
        with self._mode_read_condition:
            self._mode_read_pending.update(names)
            for name in names:
                self._mode_read_results.pop(name, None)

        try:
            interval = max(0.0, float(self.config["command_interval_s"]))
            for index, mapping in enumerate(selected):
                request = bytes((
                    mapping.can_id & 0xFF,
                    (mapping.can_id >> 8) & 0xFF,
                    0x33,
                    10,
                    0,
                    0,
                    0,
                    0,
                ))
                self._send_frame(PARAM_CAN_ID, request)
                if interval > 0.0 and index + 1 < len(selected):
                    time.sleep(interval)

            deadline = time.monotonic() + timeout
            with self._mode_read_condition:
                while not names.issubset(self._mode_read_results):
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        missing = sorted(names - self._mode_read_results.keys())
                        raise CommunicationError(
                            f"timed out reading motor CTRL_MODE (RID 10) for: {', '.join(missing)}"
                        )
                    self._mode_read_condition.wait(remaining)
                mode_codes = {name: self._mode_read_results[name] for name in names}
        finally:
            with self._mode_read_condition:
                self._mode_read_pending.difference_update(names)

        modes = {
            name: MODE_NAMES.get(code, f"UNKNOWN({code})")
            for name, code in mode_codes.items()
        }
        with self._state_lock:
            self._motor_modes.update(modes)
        return {mapping.name: modes[mapping.name] for mapping in selected}

    def _send_disable_for_mode(self, mapping: MotorJointMap, mode: str | None, repeat_count: int, interval: float):
        payload = bytes([0xFF] * 7 + [CMD_DISABLE])
        # If the mode is still unknown during an explicit disable, send disable frames to both the MIT and POS_VEL command IDs.
        can_ids = (mapping.can_id, mapping.can_id + POS_VEL_MODE_OFFSET) if mode is None else (
            self._mode_can_id(mapping, mode),
        )
        for can_id in can_ids:
            for _ in range(repeat_count):
                self._send_frame(can_id, payload)
                if interval > 0.0:
                    time.sleep(interval)

    def _write_control_mode(self, mapping: MotorJointMap, mode_code: int):
        mode_data = bytes((mapping.can_id & 0xFF, (mapping.can_id >> 8) & 0xFF, 0x55, 10, mode_code, 0, 0, 0))
        self._send_frame(PARAM_CAN_ID, mode_data)

    def _send_enable(self, mapping: MotorJointMap, mode: str, repeat_count: int, interval: float):
        payload = bytes([0xFF] * 7 + [CMD_ENABLE])
        can_id = self._mode_can_id(mapping, mode)
        for _ in range(repeat_count):
            self._send_frame(can_id, payload)
            if interval > 0.0:
                time.sleep(interval)

    def enable_motors(self, motor_names=None):
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        selected = self._select_motors(motor_names)
        unsupported = {
            mapping.name: self._motor_modes[mapping.name]
            for mapping in selected
            if self._motor_modes[mapping.name] not in {MODE_MIT, MODE_POS_VEL}
        }
        if unsupported:
            raise CommunicationError(
                f"motor mode is unknown or unsupported; read CTRL_MODE before enabling: {unsupported}"
            )
        self._explicitly_disabled = False
        self._disabled_motor_names.difference_update(mapping.name for mapping in selected)
        interval = float(self.config["command_interval_s"])
        mode_settle = float(self.config["mode_settle_s"])
        repeat_count = int(self.config["command_repeat_count"])
        failures = []

        with self._bus_lock:
        # Record the request first; hold intent must be preserved even if the serial port writes only part of the data.
            self._enabled_motor_names.update(mapping.name for mapping in selected)
            try:
                for mapping in selected:
                    old_mode = self._motor_modes[mapping.name]
                    # When POS_VEL is confirmed, follow the vendor flow: disable first, then switch to MIT;
                    # when already in MIT, do not rewrite the mode or send disable frames.
                    if old_mode != MODE_MIT:
                        self._send_disable_for_mode(mapping, old_mode, repeat_count, interval)
                        self._write_control_mode(mapping, 1)
                        if mode_settle > 0.0:
                            time.sleep(mode_settle)
                        self._motor_modes[mapping.name] = MODE_MIT

                    with self._state_lock:
                        position = self._feedback[mapping.name]["position"]
                    if not math.isfinite(float(position)):
                        raise StateError(f"cannot safely enable {mapping.name} before receiving its position")
                    q_motor = mapping.joint_to_motor_position(float(position))
                    # Before enabling, preload the measured position with the configured MIT gains,
                    # then refresh the hold command immediately after sending the FC enable command.
                    preload = _build_mit_payload(
                        mapping, float(mapping.gains["kp"]), float(mapping.gains["kd"]),
                        q_motor, 0.0, 0.0,
                    )
                    for _ in range(3):
                        self._send_frame(mapping.can_id, preload)
                        if interval > 0.0:
                            time.sleep(interval)
                    self._send_enable(mapping, MODE_MIT, repeat_count, interval)
                    for _ in range(3):
                        self._send_frame(mapping.can_id, preload)
                        if interval > 0.0:
                            time.sleep(interval)
            except Exception as exc:
                failures.append(str(exc))

        if failures:
            raise CommunicationError("; ".join(failures))

    def enable_pos_vel_motors(
        self,
        positions: Mapping[str, float],
        velocities: Mapping[str, float],
        motor_names=None,
    ):
        """Enable drives directly in POS_VEL and preload a measured-position hold."""
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        selected = self._select_motors(motor_names)
        selected_names = {mapping.name for mapping in selected}
        unsupported = {
            name: self._motor_modes[name]
            for name in selected_names
            if self._motor_modes[name] not in {MODE_MIT, MODE_POS_VEL}
            and not is_reported_unknown_motor_mode(self._motor_modes[name])
        }
        if unsupported:
            raise CommunicationError(
                f"motor mode is unsupported for POS_VEL transition: {unsupported}"
            )
        if selected_names - set(positions) or selected_names - set(velocities):
            raise StateError("POS_VEL enable requires a position and hold speed for every selected motor")
        targets = {name: float(positions[name]) for name in selected_names}
        speeds = {name: float(velocities[name]) for name in selected_names}
        if any(not math.isfinite(value) for value in (*targets.values(), *speeds.values())):
            raise ValueError("POS_VEL enable targets and speeds must be finite")

        interval = float(self.config["command_interval_s"])
        mode_settle = float(self.config["mode_settle_s"])
        repeat_count = int(self.config["command_repeat_count"])
        failures = []
        with self._bus_lock:
            was_enabled = set(self._enabled_motor_names)
            self._explicitly_disabled = False
            self._enabled_motor_names.update(selected_names)
            self._disabled_motor_names.difference_update(selected_names)
            try:
                for mapping in selected:
                    name = mapping.name
                    old_mode = self._motor_modes[name]
                    if old_mode != MODE_POS_VEL:
                        # An unrecognized mode cannot be mapped to a command ID, so send disable frames to both known mode IDs.
                        disable_mode = old_mode if old_mode == MODE_MIT else None
                        self._send_disable_for_mode(
                            mapping, disable_mode, repeat_count, interval
                        )
                        self._write_control_mode(mapping, 2)
                        if mode_settle > 0.0:
                            time.sleep(mode_settle)
                        self._motor_modes[name] = MODE_POS_VEL
                    if old_mode != MODE_POS_VEL or name not in was_enabled:
                        self._send_enable(mapping, MODE_POS_VEL, repeat_count, interval)
                    if not self.send_pos_vel(mapping, targets[name], speeds[name]):
                        raise CommunicationError(f"failed to preload POS_VEL hold for {name}")
            except Exception as exc:
                failures.append(str(exc))

        if failures:
            raise CommunicationError("; ".join(failures))

    def disable_motors(self, motor_names=None):
        """Send disable frames only in response to an explicit disable API call."""
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        selected = self._select_motors(motor_names)
        interval = float(self.config["command_interval_s"])
        repeat_count = int(self.config["command_repeat_count"])
        failures = []
        with self._bus_lock:
            for mapping in selected:
                try:
                    self._send_disable_for_mode(mapping, self._motor_modes[mapping.name], repeat_count, interval)
                except Exception as exc:
                    failures.append(f"{mapping.name}: {exc}")
        if failures:
            self._enabled_motor_names.update(mapping.name for mapping in selected)
            self._disabled_motor_names.difference_update(mapping.name for mapping in selected)
            raise CommunicationError("; ".join(failures))

    def confirm_disabled(self, motor_names=None):
        selected = self._select_motors(motor_names)
        with self._bus_lock:
            self._enabled_motor_names.difference_update(mapping.name for mapping in selected)
            self._disabled_motor_names.update(mapping.name for mapping in selected)
            self._explicitly_disabled = {mapping.name for mapping in self.motor_maps}.issubset(self._disabled_motor_names)

    def preserve_hold_intent(self, motor_names=None):
        selected = self._select_motors(motor_names)
        with self._bus_lock:
            self._enabled_motor_names.update(mapping.name for mapping in selected)
            self._disabled_motor_names.difference_update(mapping.name for mapping in selected)
            self._explicitly_disabled = False

    def send_mit(self, mapping: MotorJointMap, q: float, dq: float, tau: float, *, hold: bool = False,
                 kp=None, kd=None, wait: bool = True, _task_version=None):
        # The hold parameter is still accepted for compatibility with the legacy interface; unless mode-specific gains are explicitly configured,
        # the MIT gains are chosen uniformly.
        del hold
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        if mapping.name not in self._enabled_motor_names or self._motor_modes[mapping.name] != MODE_MIT:
            return False
        q_motor = mapping.joint_to_motor_position(float(q))
        dq_motor = mapping.joint_to_motor_velocity(float(dq))
        tau_motor = mapping.joint_to_motor_torque(float(tau))
        payload = _build_mit_payload(
            mapping,
            float(mapping.gains["kp"] if kp is None else kp),
            float(mapping.gains["kd"] if kd is None else kd),
            q_motor,
            dq_motor,
            tau_motor,
        )
        with self._bus_lock:
            if mapping.name not in self._enabled_motor_names or self._motor_modes[mapping.name] != MODE_MIT:
                return False
            return self._send_frame(
                mapping.can_id,
                payload,
                wait=wait,
                stream=not wait,
                mode=MODE_MIT,
                motor_name=mapping.name,
                task_version=_task_version,
                report_result=not wait,
            )

    def switch_motor_to_pos_vel(self, motor_name: str):
        """Switch one enabled motor to firmware position/velocity hold mode."""
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        mapping = next((item for item in self.motor_maps if item.name == motor_name), None)
        if mapping is None:
            raise StateError(f"unknown joint {motor_name}")
        if motor_name not in self._enabled_motor_names:
            raise StateError(f"{motor_name} has no enabled hold intent")
        actual_mode = self.read_motor_modes((motor_name,), timeout_s=1.0)[motor_name]
        if actual_mode == MODE_POS_VEL:
            return
        if actual_mode != MODE_MIT:
            raise CommunicationError(
                f"cannot switch {motor_name} from unsupported motor mode {actual_mode}"
            )
        interval = float(self.config["command_interval_s"])
        mode_settle = float(self.config["mode_settle_s"])
        repeat_count = int(self.config["command_repeat_count"])
        with self._bus_lock:
            old_mode = self._motor_modes[motor_name]
            self._send_disable_for_mode(mapping, old_mode, repeat_count, interval)
            self._write_control_mode(mapping, 2)
            if mode_settle > 0.0:
                time.sleep(mode_settle)
            # Record the new mode before sending FC so a concurrent MIT cycle cannot reuse the old command identifier.
            self._motor_modes[motor_name] = MODE_POS_VEL
            self._send_enable(mapping, MODE_POS_VEL, repeat_count, interval)

    def send_pos_vel(
        self,
        mapping: MotorJointMap,
        q_joint: float,
        vmax_joint: float,
        *,
        repeat=True,
        wait: bool = True,
        _task_version=None,
    ):
        """Send a POS_VEL setpoint; the drive keeps it after host TX stops."""
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        if mapping.name not in self._enabled_motor_names or self._motor_modes[mapping.name] != MODE_POS_VEL:
            return False
        q_motor = float(mapping.joint_to_motor_position(q_joint))
        vmax_motor = abs(float(vmax_joint) * float(mapping.gear_ratio))
        if not math.isfinite(q_motor) or not math.isfinite(vmax_motor):
            raise ValueError("POS_VEL setpoint must be finite")
        # Joint-space API speed limits are enforced by the planner.
        # Cartesian paths can map to higher joint velocities, so the transport layer only rejects
        # values outside the motor protocol's dq range.
        if vmax_motor > float(mapping.protocol["dq_max"]):
            raise ValueError(f"{mapping.name} POS_VEL speed exceeds the motor protocol limit")
        payload = struct.pack("<ff", q_motor, vmax_motor)
        repeat_count = int(self.config["command_repeat_count"]) if repeat else 1
        interval = float(self.config["command_interval_s"]) if repeat else 0.0
        wait_for_tx = bool(wait or repeat)
        with self._bus_lock:
            if mapping.name not in self._enabled_motor_names or self._motor_modes[mapping.name] != MODE_POS_VEL:
                return False
            for _ in range(repeat_count):
                sent = self._send_frame(
                    mapping.can_id + POS_VEL_MODE_OFFSET,
                    payload,
                    wait=wait_for_tx,
                    stream=not wait_for_tx,
                    mode=MODE_POS_VEL,
                    motor_name=mapping.name,
                    task_version=_task_version,
                    report_result=not wait_for_tx,
                )
                if not sent:
                    return False
                if interval > 0.0:
                    time.sleep(interval)
        return True

    def _receive_loop(self):
        raise_windows_control_priority(threading.current_thread().name)
        while not self._rx_stop.is_set():
            loop_now = time.monotonic()
            previous_loop_at = self._rx_last_loop_at
            self._rx_last_loop_at = loop_now
            if previous_loop_at is not None:
                self._rx_max_loop_interval_s = max(
                    self._rx_max_loop_interval_s,
                    loop_now - previous_loop_at,
                )
            try:
                port = self._serial
                if port is None:
                    return
                waiting = int(port.in_waiting)
                chunk = port.read(waiting if waiting > 0 else 1)
                if chunk:
                    received_at = time.monotonic()
                    previous_chunk_at = self._rx_last_chunk_at
                    self._rx_last_chunk_at = received_at
                    self._rx_chunks += 1
                    self._rx_bytes += len(chunk)
                    if previous_chunk_at is not None:
                        self._rx_max_chunk_interval_s = max(
                            self._rx_max_chunk_interval_s,
                            received_at - previous_chunk_at,
                        )
                    self._extract_frames(chunk)
            except Exception as exc:
                if not self._rx_stop.is_set():
                    with self._state_lock:
                        self._rx_error = str(exc)
                return

    def _status_refresh_loop(self):
        """Poll stale joints independently so motion planning does not consume the status-monitor thread's scheduling opportunities."""
        raise_windows_control_priority(threading.current_thread().name)
        while not self._status_stop.is_set():
            cycle_started = time.monotonic()
            interval = max(0.001, float(self.config["status_refresh_interval_s"]))
            try:
                self._expire_status_refresh_requests(cycle_started)
                self._refresh_next_stale_motor_status(cycle_started)
            except Exception as exc:
                with self._state_lock:
                    self._status_refresh_error = str(exc)
                    self._status_refresh_failures += 1
            remaining = interval - (time.monotonic() - cycle_started)
            if remaining > 0.0:
                self._status_stop.wait(remaining)

    def _wait_for_motor_feedback(self, motor_name, previous_received_at, timeout_s):
        """Wait for fresh feedback from the joint targeted by this status query so incomplete queries do not pile up."""
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._feedback_condition:
            while not self._status_stop.is_set():
                received_at = self._feedback[motor_name]["received_at"]
                if received_at is not None and received_at != previous_received_at:
                    return True
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False
                self._feedback_condition.wait(remaining)
        return False

    def _expire_status_refresh_requests(self, now: float):
        """Count each sent query without new feedback as an independent timeout."""
        timeout_s = max(0.001, float(self.config["status_refresh_interval_s"]))
        with self._state_lock:
            expired = [
                name for name, pending in self._status_refresh_pending.items()
                if now >= pending["deadline"]
            ]
            for name in expired:
                pending = self._status_refresh_pending.pop(name, None)
                self._status_refresh_failures += 1
                self._status_refresh_failures_by_joint[name] += 1
                self._status_refresh_consecutive_failures[name] += 1
                self._status_refresh_last_joint = name
                self._status_refresh_last_error = (
                    f"{name} status query received no new feedback within "
                    f"{float(pending.get('timeout_s', timeout_s)):.3f}s"
                )

    def _extract_frames(self, chunk: bytes):
        self._rx_buffer.extend(chunk)
        self._rx_buffer_peak_bytes = max(
            self._rx_buffer_peak_bytes,
            len(self._rx_buffer),
        )
        while True:
            header = self._rx_buffer.find(0xAA)
            if header < 0:
                self._rx_discarded_bytes += len(self._rx_buffer)
                self._rx_buffer.clear()
                return
            if header:
                self._rx_discarded_bytes += header
                self._rx_parse_errors += 1
                del self._rx_buffer[:header]
            if len(self._rx_buffer) < U2CAN_RX_FRAME_LENGTH:
                return
            if self._rx_buffer[U2CAN_RX_FRAME_LENGTH - 1] != 0x55:
                self._rx_parse_errors += 1
                self._rx_discarded_bytes += 1
                del self._rx_buffer[0]
                continue
            frame = bytes(self._rx_buffer[:U2CAN_RX_FRAME_LENGTH])
            del self._rx_buffer[:U2CAN_RX_FRAME_LENGTH]
            if frame[1] != 0x11:
                self._rx_unrecognized_frames += 1
                continue
            self._rx_valid_frames += 1
            can_id = int.from_bytes(frame[3:7], "little")
            self._process_feedback(can_id, frame[7:15])

    def _process_feedback(self, can_id: int, data: bytes):
        if len(data) < 8:
            self._rx_parse_errors += 1
            return

        # In a parameter read/write response, the first two CAN data bytes are the motor slave ID and the third byte is the opcode.
        # Recognize parameter responses first so they are not mistaken for position, velocity, and torque feedback.
        if data[2] in (0x33, 0x55):
            slave_id = int.from_bytes(data[:2], "little")
            parameter_motor = next(
                (item for item in self.motor_maps if item.can_id == slave_id),
                None,
            )
            if parameter_motor is not None and can_id in {
                0,
                parameter_motor.can_id,
                parameter_motor.master_id,
            }:
                rid = int(data[3])
                if rid == 10:
                    mode_code = int.from_bytes(data[4:8], "little")
                    mode_name = MODE_NAMES.get(mode_code, f"UNKNOWN({mode_code})")
                    with self._state_lock:
                        self._motor_modes[parameter_motor.name] = mode_name
                    if data[2] == 0x33:
                        with self._mode_read_condition:
                            if parameter_motor.name in self._mode_read_pending:
                                self._mode_read_results[parameter_motor.name] = mode_code
                                self._mode_read_condition.notify_all()
                return

        mapping = None
        if can_id == 0:
            master_nibble = data[0] & 0x0F
            mapping = next((item for item in self.motor_maps if item.master_id & 0x0F == master_nibble), None)
        else:
            mapping = next(
                (item for item in self.motor_maps if can_id in {item.can_id, item.master_id}),
                None,
            )
        if mapping is None:
            self._rx_unrecognized_frames += 1
            return

        status = (data[0] >> 4) & 0x0F
        q_uint = (data[1] << 8) | data[2]
        dq_uint = (data[3] << 4) | (data[4] >> 4)
        tau_uint = ((data[4] & 0x0F) << 8) | data[5]
        protocol = mapping.protocol
        q_motor = _uint_to_float(q_uint, -float(protocol["q_max"]), float(protocol["q_max"]), 16)
        dq_motor = _uint_to_float(dq_uint, -float(protocol["dq_max"]), float(protocol["dq_max"]), 12)
        tau_motor = _uint_to_float(tau_uint, -float(protocol["tau_max"]), float(protocol["tau_max"]), 12)
        received_at = time.monotonic()
        with self._feedback_condition:
            self._feedback[mapping.name] = {
                "position": mapping.motor_to_joint_position(q_motor),
                "velocity": mapping.motor_to_joint_velocity(dq_motor),
                "torque": mapping.motor_to_joint_torque(tau_motor),
                "status": status,
                "enabled": status == 0x1,
                "error": 0 if status in (0x0, 0x1) else status,
                "mos_temperature_c": float(data[6]),
                "coil_temperature_c": float(data[7]),
                "received_at": received_at,
            }
            self._feedback_frame_counts[mapping.name] += 1
            self._feedback_sequences[mapping.name] += 1
            self._status_refresh_consecutive_failures[mapping.name] = 0
            pending = self._status_refresh_pending.get(mapping.name)
            if (
                pending is not None
                and self._feedback_sequences[mapping.name] > pending["sequence"]
                and received_at >= pending["requested_at"]
            ):
                self._status_refresh_pending.pop(mapping.name, None)
                self._status_refresh_successes_by_joint[mapping.name] += 1
                self._status_refresh_consecutive_failures[mapping.name] = 0
                self._status_refresh_last_error = None
            self._feedback_condition.notify_all()

    def snapshot(self):
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        with self._state_lock:
            if self._rx_error is not None:
                raise CommunicationError(f"U2CAN serial receive failed: {self._rx_error}")
        now = time.monotonic()
        with self._state_lock:
            return [
                {
                    "name": mapping.name,
                    "position": float(self._feedback[mapping.name]["position"]),
                    "velocity": float(self._feedback[mapping.name]["velocity"]),
                    "torque": float(self._feedback[mapping.name]["torque"]),
                    "mos_temperature_c": self._feedback[mapping.name]["mos_temperature_c"],
                    "coil_temperature_c": self._feedback[mapping.name]["coil_temperature_c"],
                    "status": self._feedback[mapping.name]["status"],
                    "enabled": self._feedback[mapping.name]["enabled"],
                    "error": int(self._feedback[mapping.name]["error"]),
                    "feedback_sequence": self._feedback_sequences[mapping.name],
                    "status_query_consecutive_failures": (
                        self._status_refresh_consecutive_failures[mapping.name]
                    ),
                    "age_s": (
                        max(0.0, now - float(self._feedback[mapping.name]["received_at"]))
                        if self._feedback[mapping.name]["received_at"] is not None
                        else float("inf")
                    ),
                }
                for mapping in self.motor_maps
            ]

    def diagnostics(self):
        """???????????????????????"""
        now = time.monotonic()
        with self._tx_condition:
            tx_queue_depth = len(self._tx_queue)
            tx_queue_dropped = self._tx_queue_dropped
            tx_queue_max_depth = self._tx_queue_max_depth
        tx_thread_running = self._tx_thread is not None and self._tx_thread.is_alive()
        with self._state_lock:
            feedback_axes = tuple(
                {
                    "name": mapping.name,
                    "sequence": self._feedback_sequences[mapping.name],
                    "frame_count": self._feedback_frame_counts[mapping.name],
                    "last_received_monotonic": self._feedback[mapping.name]["received_at"],
                    "age_s": (
                        None if self._feedback[mapping.name]["received_at"] is None
                        else max(
                            0.0,
                            now - float(self._feedback[mapping.name]["received_at"]),
                        )
                    ),
                    "query_failures": self._status_refresh_failures_by_joint[mapping.name],
                    "query_consecutive_failures": (
                        self._status_refresh_consecutive_failures[mapping.name]
                    ),
                    "query_successes": self._status_refresh_successes_by_joint[mapping.name],
                    "query_pending": mapping.name in self._status_refresh_pending,
                }
                for mapping in self.motor_maps
            )
            last_query_age = (
                None if self._status_refresh_last_at is None
                else max(0.0, now - self._status_refresh_last_at)
            )
            last_receive_age = (
                None if self._rx_last_chunk_at is None
                else max(0.0, now - self._rx_last_chunk_at)
            )
            last_tx_age = (
                None if self._serial_tx_last_at is None
                else max(0.0, now - self._serial_tx_last_at)
            )
            return {
                "serial_open": self.connected,
                "feedback_axes": feedback_axes,
                "feedback_frame_counts": tuple(
                    (mapping.name, self._feedback_frame_counts[mapping.name])
                    for mapping in self.motor_maps
                ),
                "status_refresh_requests": self._status_refresh_requests,
                "status_refresh_failures": self._status_refresh_failures,
                "status_refresh_busy_skips": self._status_refresh_busy_skips,
                "status_refresh_last_joint": self._status_refresh_last_joint,
                "status_refresh_last_age_s": last_query_age,
                "status_refresh_pending": tuple(self._status_refresh_pending),
                "status_refresh_error": self._status_refresh_error,
                "status_refresh_last_error": self._status_refresh_last_error,
                "rx_bytes": self._rx_bytes,
                "rx_chunks": self._rx_chunks,
                "rx_valid_frames": self._rx_valid_frames,
                "rx_parse_errors": self._rx_parse_errors,
                "rx_discarded_bytes": self._rx_discarded_bytes,
                "rx_unrecognized_frames": self._rx_unrecognized_frames,
                "rx_buffer_bytes": len(self._rx_buffer),
                "rx_buffer_peak_bytes": self._rx_buffer_peak_bytes,
                "rx_last_chunk_age_s": last_receive_age,
                "rx_max_chunk_interval_s": self._rx_max_chunk_interval_s,
                "rx_max_loop_interval_s": self._rx_max_loop_interval_s,
                "serial_nonblocking": self._serial_fd is not None,
                "serial_low_latency_enabled": self._serial_low_latency,
                "tx_queue_depth": tx_queue_depth,
                "tx_queue_capacity": _TX_QUEUE_CAPACITY,
                "tx_queue_max_depth": tx_queue_max_depth,
                "tx_queue_dropped": tx_queue_dropped,
                "tx_thread_running": tx_thread_running,
                "serial_tx_frames": self._serial_tx_frames,
                "serial_tx_failures": self._serial_tx_failures,
                "serial_tx_last_age_s": last_tx_age,
                "serial_tx_max_write_s": self._serial_tx_max_write_s,
                "serial_tx_last_error": self._serial_tx_last_error,
                "receive_error": self._rx_error,
            }

    def refresh_stale_motor_status(self):
        """?????????????????????????"""
        self._expire_status_refresh_requests(time.monotonic())
        self._refresh_next_stale_motor_status(time.monotonic())

    def _refresh_next_stale_motor_status(self, now: float | None = None):
        """??????????????????????"""
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        with self._state_lock:
            if self._rx_error is not None:
                raise CommunicationError(f"U2CAN serial receive failed: {self._rx_error}")
        current_time = time.monotonic() if now is None else float(now)
        interval = max(0.001, float(self.config["status_refresh_interval_s"]))
        response_timeout = max(0.03, interval * 3.0)
        with self._state_lock:
            selected_index = None
            count = len(self.motor_maps)
            for offset in range(count):
                index = (self._status_refresh_cursor + offset) % count
                mapping = self.motor_maps[index]
                name = mapping.name
                received_at = self._feedback[name]["received_at"]
                last_request_at = self._status_refresh_last_request_at[name]
                stale = (
                    received_at is None
                    or current_time - float(received_at) >= interval
                )
                retry_due = (
                    last_request_at is None
                    or current_time - float(last_request_at) >= interval
                )
                if (
                    stale
                    and retry_due
                    and name not in self._status_refresh_pending
                ):
                    selected_index = index
                    break
            if selected_index is None:
                return None
            mapping = self.motor_maps[selected_index]
            name = mapping.name
            sequence_before = self._feedback_sequences[name]
            self._status_refresh_cursor = (selected_index + 1) % count

        request = bytes((
            mapping.can_id & 0xFF,
            (mapping.can_id >> 8) & 0xFF,
            0xCC,
            0,
            0,
            0,
            0,
            0,
        ))
        requested_at = time.monotonic()
        try:
            sent = self._try_send_status_frame(PARAM_CAN_ID, request)
        except Exception as exc:
            with self._state_lock:
                self._status_refresh_failures += 1
                self._status_refresh_failures_by_joint[name] += 1
                self._status_refresh_consecutive_failures[name] += 1
                self._status_refresh_last_joint = name
                self._status_refresh_last_at = time.monotonic()
                self._status_refresh_last_error = str(exc)
                self._status_refresh_error = str(exc)
            return None
        if not sent:
            return None

        sent_at = time.monotonic()
        with self._state_lock:
            self._status_refresh_requests += 1
            self._status_refresh_last_joint = name
            self._status_refresh_last_at = sent_at
            self._status_refresh_last_request_at[name] = sent_at
            self._status_refresh_error = None
            if (
                self._feedback_sequences[name] > sequence_before
                and self._feedback[name]["received_at"] is not None
                and float(self._feedback[name]["received_at"]) >= requested_at
            ):
                self._status_refresh_successes_by_joint[name] += 1
                self._status_refresh_consecutive_failures[name] = 0
                self._status_refresh_last_error = None
            else:
                self._status_refresh_pending[name] = {
                    "sequence": sequence_before,
                    "requested_at": requested_at,
                    "deadline": sent_at + response_timeout,
                    "timeout_s": response_timeout,
                }
        return name

    def clear_faults(self, motor_name: str | None = None):
        if not self.connected:
            raise StateError("U2CAN serial transport is not connected")
        selected = [mapping for mapping in self.motor_maps if motor_name is None or mapping.name == motor_name]
        if motor_name is not None and not selected:
            raise StateError(f"unknown joint {motor_name}")
        payload = bytes([0xFF] * 7 + [CMD_CLEAR_ERROR])
        interval = float(self.config["command_interval_s"])
        repeat_count = int(self.config["command_repeat_count"])
        failures = []
        with self._bus_lock:
            for mapping in selected:
                for _ in range(repeat_count):
                    try:
                        self._send_frame(self._mode_can_id(mapping, self._motor_modes[mapping.name]), payload)
                    except Exception as exc:
                        failures.append(mapping.name)
                    if interval > 0.0:
                        time.sleep(interval)
        if failures:
            raise CommunicationError(f"fault clear command failed for: {', '.join(sorted(set(failures)))}")

    def close(self):
        if self._closed:
            return
        # Releasing communication resources does not send 0xFD or wait for disable feedback.
        self._closed = True
        self._rx_stop.set()
        self._status_stop.set()
        self._tx_stop.set()
        with self._tx_condition:
            self._tx_condition.notify_all()
        port = self._serial
        if port is not None:
            try:
                cancel_read = getattr(port, "cancel_read", None)
                if cancel_read is not None:
                    cancel_read()
            except Exception:
                pass
        thread = self._rx_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=0.2)
        status_thread = self._status_thread
        if status_thread is not None and status_thread is not threading.current_thread():
            status_thread.join(timeout=0.2)
        tx_thread = self._tx_thread
        if tx_thread is not None and tx_thread is not threading.current_thread():
            tx_thread.join(timeout=0.2)
        if port is not None:
            try:
                port.close()
            finally:
                self._serial = None
        if tx_thread is not None and tx_thread is not threading.current_thread():
            tx_thread.join(timeout=0.2)
        self._rx_buffer.clear()

    def update_runtime_config(self, config: Mapping):
        self.config = config["transport"]
        self.motor_maps = tuple(MotorJointMap.from_config(name, value) for name, value in config["motors"].items())
