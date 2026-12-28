# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import math
import threading
from numbers import Real
from typing import Any, Literal

from .udp_client import UDPClient


MotionCommand = tuple[float, float, float, float, float, float]
MotionControlType = Literal["Motion_Ctrl", "Real_Motion_Ctrl"]


class RobotControl:
    """DeepRobotics Lynx UDP controller."""

    def __init__(
        self,
        tar_ip: str,
        tar_port: int,
        timeout: float = 3.0,
        ctl_hz: float = 20.0,
    ) -> None:
        if ctl_hz <= 0.0:
            raise ValueError("ctl_hz must be positive")

        self.udp_client = UDPClient(
            tar_ip,
            tar_port,
            timeout=timeout,
        )
        self._ctl_hz = float(ctl_hz)

        # Update the command and control type together so the send thread never
        # reads a mismatched pair.
        self._mctl_lock = threading.Lock()
        self._mctl_cmd: MotionCommand | None = None
        self._mctl_type: MotionControlType | None = None

        self._mctl_stop_event = threading.Event()
        self._mctl_thread: threading.Thread | None = None

        # Allow only one time-bounded motion at a time.
        self._exec_lock = threading.Lock()

        # Used by close() to wake move_for() early.
        self._close_event = threading.Event()
        self._closed = False

    def _ensure_open(self) -> None:
        if self._closed or self._close_event.is_set():
            raise RuntimeError("RobotControl is closed or closing")

    @staticmethod
    def _make_command(
        x: float,
        y: float,
        z: float,
        roll: float,
        pitch: float,
        yaw: float,
    ) -> MotionCommand:
        values = (x, y, z, roll, pitch, yaw)

        for value in values:
            if not isinstance(value, Real):
                raise TypeError("motion control values must be real numbers")
            if not math.isfinite(float(value)):
                raise ValueError("motion control values must be finite")

        return tuple(float(value) for value in values)  # type: ignore[return-value]

    @staticmethod
    def _validate_control_type(mc_type: str) -> MotionControlType:
        if mc_type not in ("Motion_Ctrl", "Real_Motion_Ctrl"):
            raise ValueError(f"unsupported motion control type: {mc_type!r}")
        return mc_type

    def cur_state(self) -> None:
        """Query the current robot state."""
        self._ensure_open()
        self.udp_client._send_udp("Current_State", {})

    def msc(self, mp: int) -> None:
        """Change motion state: 1 stand, 4 sit, 16 mobility, 17 RL."""
        self._ensure_open()
        self.udp_client._send_udp(
            "Motion_Sta_Chge",
            {"MotionParam": int(mp)},
        )

    def mgc(self, gp: int) -> None:
        """Change gait."""
        self._ensure_open()
        self.udp_client._send_udp(
            "Motion_Gait_Chge",
            {
                "GaitParam": int(gp),
                "ActionParam": 0,
            },
        )

    def _send_motion_once(
        self,
        command: MotionCommand,
        mc_type: MotionControlType,
    ) -> Any:
        x, y, z, roll, pitch, yaw = command
        return self.udp_client._send_udp(
            mc_type,
            {
                "X": x,
                "Y": y,
                "Z": z,
                "Roll": roll,
                "Pitch": pitch,
                "Yaw": yaw,
            },
        )

    def _motion_loop(self) -> None:
        """Send the current motion command periodically at ctl_hz."""
        try:
            while not self._mctl_stop_event.is_set():
                with self._mctl_lock:
                    command = self._mctl_cmd
                    mc_type = self._mctl_type

                if command is None or mc_type is None:
                    break

                try:
                    self._send_motion_once(command, mc_type)
                except Exception as exc:
                    print(f"[motion] UDP send failed: {exc}")

                if self._mctl_stop_event.wait(1.0 / self._ctl_hz):
                    break
        finally:
            print("[motion] motion send thread exited")

    def mctl(
        self,
        x: float,
        y: float,
        z: float = 0.0,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        mc_type: str = "Motion_Ctrl",
    ) -> None:
        """Start or update the periodic motion command.

        Motion_Ctrl takes ratio values; Real_Motion_Ctrl takes direct control
        values. main.py validates the ranges for each interface.
        """
        self._ensure_open()
        command = self._make_command(x, y, z, roll, pitch, yaw)
        control_type = self._validate_control_type(mc_type)

        if control_type == "Motion_Ctrl":
            self.mgc(gp=0x3002)
        elif control_type == "Real_Motion_Ctrl":
            self.mgc(gp=0x1001)

        with self._mctl_lock:
            self._mctl_cmd = command
            self._mctl_type = control_type

        if self._mctl_thread is not None and self._mctl_thread.is_alive():
            return

        self._mctl_stop_event.clear()
        self._mctl_thread = threading.Thread(
            target=self._motion_loop,
            name="lynx-motion-control",
            daemon=True,
        )
        self._mctl_thread.start()

    def _end_periodic_send(self) -> None:
        """End periodic sending without sending another motion command."""
        self._mctl_stop_event.set()
        thread = self._mctl_thread

        if thread is not None and thread is not threading.current_thread():
            thread.join()

        self._mctl_thread = None
        with self._mctl_lock:
            self._mctl_cmd = None
            self._mctl_type = None

    def move_for(
        self,
        x: float,
        y: float,
        yaw: float,
        duration: float,
        *,
        mc_type: str,
    ) -> None:
        """Send a motion command periodically for a bounded duration."""
        if not isinstance(duration, Real) or not math.isfinite(float(duration)):
            raise ValueError("duration must be a finite real number")
        if duration <= 0.0:
            raise ValueError("duration must be greater than 0")

        control_type = self._validate_control_type(mc_type)

        with self._exec_lock:
            self._ensure_open()
            self.mctl(
                x=x,
                y=y,
                yaw=yaw,
                mc_type=control_type,
            )
            try:
                self._close_event.wait(float(duration))
            finally:
                self._end_periodic_send()

    def close(self) -> None:
        """Stop periodic sending and close UDP without sending a zero command."""
        if self._closed:
            return

        self._close_event.set()

        # Let any active move_for() leave through its finally block first.
        with self._exec_lock:
            if self._closed:
                return

            self._end_periodic_send()
            self._closed = True
            self.udp_client.close()

        print("[robot] RobotControl closed")
