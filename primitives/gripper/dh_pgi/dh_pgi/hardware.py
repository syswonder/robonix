# SPDX-License-Identifier: MulanPSL-2.0
"""One exclusive serial connection and at most one outstanding position write."""
from concurrent.futures import Future
from dataclasses import dataclass, replace
import json
import logging
import threading
import time
import uuid

import serial
from pgi_hand.motion import (GuardedPort, MotionRejected, MotionUnknown, PGISettings,
                             check_closing, check_opening, target_from_width)
from pgi_hand.protocol import (CommandRejected, ModbusError, OutcomeUnknown, READABLE_REGISTERS,
                               read_before_deadline, write_position_once)
from robonix_device_guard import Busy, Guard, Unavailable

from .config import Installation
from .preparation import prepare


logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class Reading:
    session_id: str
    stamp_ns: int
    hand: dict
    fault: str
    settings: PGISettings


def detail(error):
    if isinstance(error, (OSError, OutcomeUnknown)):
        return f"PGI I/O failed ({type(error).__name__})"
    return str(error) or type(error).__name__


def _invalid(hand, settings):
    if hand["grip_status_raw"] not in (0, 1, 2, 3):
        return "Unknown PGI status"
    if max(hand["position_raw"], hand["target_position_raw"]) > 1000:
        return "Invalid PGI position"
    if hand["initialization_raw"] != 1 or hand["io_mode_raw"] != 0:
        return "PGI initialization or IO mode is invalid"
    try:
        settings.check_setpoints(hand)
    except MotionRejected as error:
        return str(error)
    return ""


class Hardware:
    def __init__(self):
        self._io = threading.Lock()
        self._state = threading.Condition()
        self._stop = threading.Event()
        self._stop.set()
        self._session = ""
        self._cleanup = None
        self._generation = 0
        self._port = self._guard = self._installation = None
        self._fault = self._stop_error = ""
        self._worker = self._reading = None
        self._holding = False
        self._contact_error = ""
        self._unverified = None
        self._peer_waiting = False

    def _cleaning(self):
        return self._cleanup is not None and self._cleanup.is_alive()

    def initialize(self, settings):
        with self._state:
            if self._io.locked() or self._guard or self._fault or self._cleaning():
                raise Unavailable("Close and inspect the PGI before reconfiguration")
            self._installation = None
            self._installation = Installation(settings)

    @property
    def settings(self):
        installation = self._installation
        if installation is None:
            raise Unavailable("PGI is unconfigured")
        return installation.pgi

    def activate(self):
        if not self._io.acquire(False):
            raise Busy("PGI operation in progress")
        try:
            with self._state:
                if self._session:
                    return
                if not self._installation or self._guard or self._fault or self._cleaning():
                    raise Unavailable("PGI is unconfigured, closing or faulted")
                generation = self._generation
            self._guard = Guard(self._installation.directory, "gripper",
                                require_task_owner=self._installation.require_owner)
            try:
                with self._guard.operation():
                    self._connect(generation)
            except BaseException:
                with self._state:
                    closing = self._cleaning()
                if not closing:
                    self._close()
                raise
        finally:
            self._io.release()

    def _connect(self, generation):
        try:
            self._port = serial.Serial(self._installation.serial_port, baudrate=self.settings.baudrate,
                                       timeout=.25, write_timeout=.25, exclusive=True)
            self._read_idle(time.monotonic() + 4)
        except Exception as error:
            if self._holding or self._guard.in_use():
                self._latch(detail(error))
            raise
        with self._state:
            if generation != self._generation:
                raise Unavailable("PGI activation canceled")
            session = uuid.uuid4().hex
            self._guard.publish_session(session, self._installation.digest)
            self._session = session
            self._stop.clear()

    def _latch(self, message):
        self._fault = self._fault or message
        self._guard.mark_pending(stop_failed=True)

    def wait(self, seconds):
        return self._stop.wait(seconds)

    def session(self, expected=""):
        with self._state:
            if not self._session or (expected and self._session != expected):
                raise Unavailable("Inactive or changed PGI session")
            return self._session

    def _read(self, deadline):
        stamp = time.time_ns()
        values = {address: read_before_deadline(self._port, self.settings.slave_id, address, .25, deadline)
                  for address in READABLE_REGISTERS}
        hand = dict(initialization_raw=values[0x0200], grip_status_raw=values[0x0201],
                    position_raw=values[0x0202], io_mode_raw=values[0x0402],
                    force_setpoint_percent=values[0x0101], target_position_raw=values[0x0103],
                    speed_setpoint_percent=values[0x0104])
        if self._worker:
            logger.info("PGI feedback %s", json.dumps({"stamp_ns": stamp, **hand}))
        return Reading(self._session, stamp, hand, self._fault, self.settings)

    def _idle_configuration_fault(self, hand):
        # A task can own the devices before its first write.
        return (not self._holding and hand["grip_status_raw"] == 1
                and hand["position_raw"] == hand["target_position_raw"] <= 1000
                and hand["initialization_raw"] in (0, 1) and hand["io_mode_raw"] == 0
                and not self._guard.pending())

    def _resolve_write(self, sample):
        # Only the writer can finish its pending operation, using fresh readback.
        if self._unverified is None or self._fault:
            return sample
        hand = sample.hand
        field, value, closing = self._unverified
        if hand[field] != value or hand["initialization_raw"] != 1 or hand["io_mode_raw"] != 0:
            return sample
        if field == "target_position_raw" and _invalid(hand, self.settings):
            return sample
        if closing and hand["grip_status_raw"] == 2 and hand["position_raw"] >= value:
            sample = self._observe(value, opening=False)
        elif (hand["grip_status_raw"] != 1
              or not 0 <= hand["position_raw"] == hand["target_position_raw"] <= 1000):
            return sample
        self._guard.complete()
        self._unverified = None
        return sample

    def _check_pending(self):
        if self._unverified is not None:
            self._resolve_write(self._read(time.monotonic() + 4))
        if self._unverified is not None or (not self._peer_waiting and self._guard.pending()):
            raise Unavailable("Unresolved operation requires physical review")

    def _peer_contact(self, confirmed):
        # A standalone arm cannot query PGI feedback through the shared pick skill.
        if self._peer_waiting and confirmed:
            self._guard.complete()
            self._peer_waiting = False
        elif (not confirmed and not self._installation.require_owner
              and self._guard.peer_active() and not self._guard.pending()):
            self._guard.mark_pending()
            self._peer_waiting = True

    def _read_idle(self, deadline, *, target=None):
        try:
            sample = self._read(deadline)
        except Exception as error:
            if self._holding:
                self._latch(detail(error))
            raise
        sample = self._resolve_write(sample)
        if self._unverified is not None:
            return replace(sample, fault=self._fault or "PGI write not confirmed")
        hand = sample.hand
        status = hand["grip_status_raw"]
        reason = _invalid(hand, self.settings)
        if not reason and status == 0:
            reason = "Unexpected PGI motion"
        if reason:
            if not self._idle_configuration_fault(hand):
                self._latch(reason)
            return replace(sample, fault=self._fault or reason)
        if status == 3:
            self._peer_contact(False)
            return replace(sample, fault=self._fault or "PGI reports dropped object")
        reason, self._contact_error = self._contact_error, ""
        if self._holding and status == 1:
            reason = "PGI contact lost without an opening command"
        self._holding = status == 2
        opening = target is not None and target > hand["position_raw"]
        self._peer_contact(not reason)
        if opening:
            # An explicit opening still needs a valid current reading and check_opening.
            return sample
        return replace(sample, fault=self._fault or reason)

    def status(self, session_id=""):
        with self._state:
            session = self.session(session_id)
            if self._worker:
                # The observer owns the wire. Wait for a new acquisition only.
                previous = self._reading
                self._state.wait_for(lambda: self._reading is not previous or not self._worker
                                     or not self._session, timeout=5)
                self.session(session)
                if self._reading and self._reading is not previous:
                    return self._reading
            if not self._io.acquire(False):
                raise Busy("PGI serial line is busy")
        try:
            with self._guard.operation():
                self.session(session)
                sample = self._read_idle(time.monotonic() + 4)
                self.session(session)
                if not sample.fault and self._guard.pending():
                    return replace(sample, fault="Unresolved operation requires physical review")
                return sample
        finally:
            self._io.release()

    def prepare(self, session_id, context):
        if not session_id or not self._io.acquire(False):
            raise Busy("PGI session missing or busy")
        try:
            self.session(session_id)
            if not self._installation.opening:
                raise MotionRejected("PGI preparation requires opening permission")
            with self._guard.operation():
                self._check_pending()
                if self._fault or self._holding:
                    raise Unavailable(self._fault or "Cannot prepare a loaded or unresolved PGI")
                self._prepare_locked(context)
        finally:
            self._io.release()

    def _prepare_locked(self, context):
        deadline = time.monotonic() + 8
        pending = None

        def check():
            self._check_command(context)
            if self._stop.is_set() or not context.is_active() or time.monotonic() >= deadline:
                raise MotionRejected("PGI preparation canceled or expired")

        def before_write(address, value):
            nonlocal pending
            if pending is None:
                self._guard.mark_pending()
            # No outstanding command here. Each previous write has been read back.
            try:
                check()
            except Exception:
                self._guard.complete()
                pending = None
                raise
            field = {0x0100: "initialization_raw", 0x0101: "force_setpoint_percent",
                     0x0104: "speed_setpoint_percent"}[address]
            pending = field, value, False

        def read_idle(*, allow_uninitialized=False):
            hand = self._read(deadline).hand
            if (hand["grip_status_raw"] != 1 or hand["io_mode_raw"] != 0
                    or not 0 <= hand["position_raw"] == hand["target_position_raw"] <= 1000
                    or hand["initialization_raw"] not in ((0, 1) if allow_uninitialized else (1,))):
                raise MotionRejected("PGI preparation requires an idle, empty gripper at target in IO mode 0")
            return hand

        check()
        hand = read_idle(allow_uninitialized=True)
        try:
            prepare(self._port, self.settings, hand, read_idle, before_write, deadline)
        except CommandRejected:
            self._guard.complete()
            raise
        except Exception:
            if pending:
                self._unverified = pending
                self._resolve_write(self._read(deadline))
            raise
        if pending:
            self._guard.complete()
        check()

    def move(self, opening_width_m, context=None):
        session = self.session()
        target = target_from_width(opening_width_m, self.settings)
        accepted = Future()
        with self._state:
            self.session(session)
            if self._fault:
                raise Unavailable(self._fault)
            if not self._io.acquire(False):
                raise Busy("PGI is busy")
            self._worker = threading.Thread(target=self._command, args=(target, context, accepted),
                                            name="pgi-move", daemon=True)
            try:
                self._worker.start()
            except BaseException:
                self._worker = None
                self._io.release()
                raise
        accepted.result()

    def _command(self, target, context, accepted):
        rejection = None
        try:
            with self._guard.operation():
                self._check_pending()
                self._check_command(context)
                self._dispatch(target, context, accepted)
        except BaseException as error:
            if not accepted.done():
                rejection = error
            elif not self._fault:
                self._contact_error = detail(error)
        finally:
            with self._state:
                self._worker = self._reading = None
                self._io.release()
                self._state.notify_all()
            if rejection is not None:
                accepted.set_exception(rejection)

    def _check_command(self, context):
        self._installation.check_motion()
        try:
            self._guard.check_command(context, self._installation.require_owner,
                                      self.session(), self._installation.digest)
        except OSError as error:
            raise Unavailable("Cannot read the task or device session record") from error

    def _preflight(self, target, deadline):
        sample = self._read_idle(deadline, target=target)
        if sample.fault:
            if self._fault:
                raise Unavailable(sample.fault)
            raise MotionRejected(sample.fault)
        hand = sample.hand
        settings = {key: hand[key] for key in (
            "force_setpoint_percent", "target_position_raw", "speed_setpoint_percent")}
        feedback = {**hand, "configuration": settings}
        delta = target - hand["position_raw"]
        travel = self._installation.max_travel_raw
        if delta < 0:
            check_closing(feedback, -delta, self.settings, max_travel_raw=travel)
        elif delta > 0 and self._installation.opening:
            check_opening(feedback, target, self.settings, max_travel_raw=travel)
            self._peer_contact(True)
        else:
            raise MotionRejected("Opening is disabled or the request is a no-op")
        return delta > 0

    def _dispatch(self, target, context, accepted):
        deadline = time.monotonic() + 5
        submitted = False

        def canceled():
            return self._stop.is_set() or (context is not None and not context.is_active())

        def before_write():
            nonlocal submitted
            if canceled() or time.monotonic() >= deadline:
                raise MotionRejected("PGI command canceled or expired before write")
            self._guard.mark_pending()
            try:
                self._check_command(context)
                if canceled() or time.monotonic() >= deadline:
                    raise MotionRejected("PGI command canceled or expired during synchronization")
            except (OSError, ValueError) as error:
                self._guard.complete()
                raise MotionRejected("PGI installation changed before write") from error
            except (Unavailable, MotionRejected):
                self._guard.complete()
                raise
            submitted = True

        opening = self._preflight(target, deadline)
        try:
            port = GuardedPort(self._port, before_write)
            try:
                write_position_once(port, self.settings.slave_id, target, .25)
                if read_before_deadline(self._port, self.settings.slave_id, 0x0103, .25, deadline) != target:
                    raise MotionUnknown("PGI target readback differs after write")
            except (OutcomeUnknown, MotionUnknown, ModbusError, OSError) as error:
                if not submitted:
                    raise
                # A lost reply fails the request even if observation later confirms the write.
                accepted.set_exception(error)
            else:
                if canceled():
                    message = "Canceled during PGI dispatch. Inspect the gripper"
                    self._latch(message)
                    raise Unavailable(message)
                accepted.set_result(None)
            self._observe(target, opening)
            self._guard.complete()
        except CommandRejected:
            self._guard.complete()
            raise
        except MotionRejected:
            raise
        except BaseException as error:
            # The protocol wraps exceptions raised by the pre-write gate.
            if not submitted and isinstance(error.__cause__, (MotionRejected, Unavailable)):
                raise error.__cause__ from None
            if submitted and not self._fault:
                self._unverified = "target_position_raw", target, not opening
            if self._holding and isinstance(error, (ModbusError, OSError)):
                self._latch(detail(error))
            raise

    def _observe(self, target, opening):
        deadline = time.monotonic() + 5
        contact = None
        while True:
            time.sleep(.05)
            sample = self._read(deadline)
            hand = sample.hand
            if reason := _invalid(hand, sample.settings):
                raise Unavailable(reason)
            if hand["target_position_raw"] != target:
                raise Unavailable("PGI target changed during observation")
            status, position = hand["grip_status_raw"], hand["position_raw"]
            if status == 3 or (contact and status != 2):
                self._contact_error = ("PGI reports dropped object" if status == 3
                                       else "PGI contact did not remain stable")
                contact = None
            if status == 2 and not opening:
                since, low, high = contact or (time.monotonic(), position, position)
                low, high = min(low, position), max(high, position)
                if low < target or high - low > 2:
                    raise Unavailable("PGI contact position outside the permitted range")
                if time.monotonic() - since >= .3:
                    self._holding = True
                    return sample
                contact = since, low, high
            elif status == 1 and position == target:
                self._holding = False
                return sample
            with self._state:
                self._reading = replace(sample, fault=self._contact_error)
                self._state.notify_all()

    def _close(self):
        if self._port is not None:
            self._port.close()
            self._port = None
        if self._guard is not None:
            self._guard.close()
            self._guard = None
            self._unverified = None
            self._peer_waiting = False
            self._contact_error = ""
            self._holding = False

    def deactivate(self, timeout_s=14):
        with self._state:
            self._generation += 1
            self._stop.set()
            self._session = ""
            self._state.notify_all()
            if not self._cleaning() and self._guard is None and not self._io.locked():
                if self._stop_error:
                    raise Unavailable(self._stop_error)
                return
            if not self._cleaning():
                self._cleanup = threading.Thread(target=self._shutdown, name="pgi-close", daemon=True)
                self._cleanup.start()
            worker = self._cleanup
        worker.join(timeout_s)
        if worker.is_alive():
            raise Unavailable("PGI cleanup deadline expired")
        if self._stop_error:
            raise Unavailable(self._stop_error)

    def _shutdown(self):
        # Keep the serial owner until the observer has finished even if the RPC expires.
        with self._io:
            try:
                if self._port is not None:
                    with self._guard.operation():
                        self._confirm_stopped()
            except Exception as error:
                self._stop_error = "PGI stop unconfirmed. " + detail(error)
                try:
                    self._latch(self._stop_error)
                except Exception as marker_error:
                    self._stop_error += " Cannot record fault. " + detail(marker_error)
            try:
                self._close()
            except Exception as error:
                self._stop_error += " PGI close failed. " + detail(error)
                self._fault = self._stop_error

    def _confirm_stopped(self):
        deadline = time.monotonic() + 5
        while True:
            sample = self._read(deadline)
            hand = sample.hand
            if hand["grip_status_raw"] in (0, 3):
                time.sleep(.05)
                continue
            if reason := _invalid(hand, self.settings):
                if self._idle_configuration_fault(hand):
                    return
                raise Unavailable(reason)
            self._resolve_write(sample)
            self._peer_contact(True)
            return
