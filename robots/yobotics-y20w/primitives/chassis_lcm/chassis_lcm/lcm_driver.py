#!/usr/bin/env python3
from __future__ import annotations

import logging
import math
import time
from typing import Optional

from chassis_lcm.lcm_types.navigationtmp import navigationtmp


log = logging.getLogger("chassis_lcm.driver")


class LcmChassisDriver:
    """Publish Y20W navigationtmp frames on NAV_CONTROL."""

    def __init__(
        self,
        lcm_url: str,
        channel: str,
        walk_state: int,
        stop_state: Optional[int],
        dry_run: bool,
    ) -> None:
        self._lcm_url = lcm_url
        self._channel = channel
        self._walk_state = int(walk_state)
        self._stop_state = (
            self._walk_state
            if stop_state is None
            else int(stop_state)
        )
        self._dry_run = bool(dry_run)

        self._lcm = None
        if not self._dry_run:
            import lcm

            self._lcm = lcm.LCM(self._lcm_url)

    @staticmethod
    def _check_value(name: str, value: float) -> float:
        value = float(value)

        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")

        return value

    def send_velocity(
        self,
        vx: float,
        vy: float,
        wz: float,
        *,
        state: Optional[int] = None,
    ) -> None:
        vx = self._check_value("vx", vx)
        vy = self._check_value("vy", vy)
        wz = self._check_value("wz", wz)

        message_state = (
            self._walk_state
            if state is None
            else int(state)
        )

        log.info("%s channel=%s velocity=[%.3f, %.3f, %.3f] state=%d",
                 "DRY RUN" if self._dry_run else "LCM",
                 self._channel, vx, vy, wz, message_state)
        if self._dry_run:
            return

        if self._lcm is None:
            raise RuntimeError("LCM is not initialized")

        msg = navigationtmp()

        # The Y20W controller reads yaw rate from velocity[2].
        msg.velocity[0] = vx
        msg.velocity[1] = vy
        msg.velocity[2] = wz

        msg.yaw_velocity = 0.0
        msg.yaw_cmd = 0.0
        msg.state = message_state

        self._lcm.publish(
            self._channel,
            msg.encode(),
        )

    def send_stop(self) -> None:
        self.send_velocity(
            vx=0.0,
            vy=0.0,
            wz=0.0,
            state=self._stop_state,
        )

    def send_stop_frames(
        self,
        count: int,
        interval_sec: float,
    ) -> None:
        count = max(1, int(count))
        interval_sec = max(0.001, float(interval_sec))

        for index in range(count):
            if index:
                time.sleep(interval_sec)
            self.send_stop()
