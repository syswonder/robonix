# SPDX-License-Identifier: MulanPSL-2.0
"""finger_gesture — show safe static gestures on a dexterous hand.

LLM-callable MCP tools for any hand primitive whose hand/info reports the
standard (finger, type) bend groups and the thumb oppose group:

  * show_gesture(gesture, hold_s) — move to one safe static pose, hold it for
                                    hold_s seconds, then return to open.
  * count_to_five(hold_s)         — show 1, 2, 3, 4, 5 fingers, reopening the
                                    hand immediately after each number.
  * finger_dance(duration_s)      — rhythmic phased finger wave (plus optional
                                    sway/thumb-roll when the layout reports
                                    them), returning to a safe rest pose when
                                    done.

The skill is a pure robonix consumer — it discovers the hand primitive via
atlas and drives it over gRPC (hand/info + hand/move_finger); it never touches
the hardware bus. Poses are defined as contract-standard (finger, type) groups,
not axis names, so the skill is layout-agnostic.

Lifecycle (skill-kind): rbnx boot stops at INACTIVE; the executor fires
CMD_ACTIVATE on the first MCP call. on_activate connects the hand primitive;
on_deactivate opens the hand and drops the handle.
"""
from __future__ import annotations

import logging
import threading

from robonix_api import Skill, Ok, Err, Deferred

finger_gesture = Skill(id="finger_gesture", namespace="robonix/skill/finger_gesture")

# Codegen output (rbnx codegen --mcp): typed dataclasses derived from
# capabilities/lib/finger_gesture/srv/*.srv.
from finger_gesture_mcp import (  # noqa: E402
    CountToFive_Request,
    CountToFive_Response,
    FingerDance_Request,
    FingerDance_Response,
    ShowGesture_Request,
    ShowGesture_Response,
)

from finger_gesture.dance import (  # noqa: E402
    INTERVAL_S,
    frame,
    parse_duration_s,
    total_steps,
)
from finger_gesture.poses import (  # noqa: E402
    ALIAS_NAMES,
    COUNT_SEQUENCE,
    GESTURE_NAMES,
    parse_hold_s,
    pose_vector,
    resolve_gesture,
)

log = logging.getLogger("finger_gesture")


class _CancelFlag(threading.Event):
    """Interrupt flag that remembers whether deactivate or shutdown raised it."""

    def __init__(self) -> None:
        super().__init__()
        self.reason: str | None = None

    def interrupt(self, reason: str) -> None:
        self.reason = reason
        self.set()

    def clear(self) -> None:
        self.reason = None
        super().clear()


_state: dict = {
    "hand": None,
    "lock": threading.Lock(),
    # Set by deactivate()/shutdown() to interrupt an in-flight hold; cleared
    # on activate().
    "cancel": _CancelFlag(),
}

_SUPPORTED = ", ".join(GESTURE_NAMES + ALIAS_NAMES)


class _Cancelled(Exception):
    """Raised when deactivate()/shutdown() interrupts an active gesture."""


def _show(hand, gesture: str, hold_s: float, cancel: threading.Event) -> None:
    """Move to the named pose, hold it (interruptibly), then return to open
    (always). An open_hand() failure never masks the primary exception."""
    pose = pose_vector(gesture)
    primary_exc = None
    try:
        if cancel.is_set():
            raise _Cancelled("gesture interrupted by deactivate/shutdown")
        hand.set_pose(pose)
        if cancel.wait(hold_s):
            raise _Cancelled("gesture interrupted by deactivate/shutdown")
    except BaseException as exc:  # noqa: BLE001
        primary_exc = exc
        raise
    finally:
        # Return to the safe open pose regardless of how the hold ended —
        # except on shutdown, which promises no motion while closing channels.
        if getattr(cancel, "reason", None) != "shutdown":
            try:
                hand.open_hand()
            except Exception:  # noqa: BLE001
                if primary_exc is None:
                    raise
                log.exception("best-effort open_hand failed after gesture error")


# ── @finger_gesture.mcp: the LLM-callable tool ───────────────────────
@finger_gesture.mcp("robonix/skill/finger_gesture/show_gesture")
def show_gesture(req: ShowGesture_Request) -> ShowGesture_Response:
    """Show one safe static gesture and hold it, then return the hand to open.
    Use this when the user asks the hand to make a gesture or pose: a peace
    sign / scissors / victory / V sign (two), a point (one), a fist (rock),
    an open hand (paper / five), three fingers, four fingers, thumbs up, a
    shaka / six, a claw, or rock-paper-scissors.
    Supported `gesture` values: open (also paper/five), fist (also rock),
    point (also one), peace (also scissors/victory/two), three, four,
    thumbs_up (also thumb_up/like), six (also shaka/phone/call_me),
    claw (also half_grip), relaxed (also rest).
    Optional `hold_s` is how long to hold the pose in seconds (empty = 2 s;
    capped at 10 s). Blocks until the gesture finishes and the hand is open
    again. Returns ok=true if the pose was held and the hand reopened."""
    try:
        name = resolve_gesture(req.gesture)
        hold_s = parse_hold_s(req.hold_s)
    except ValueError as exc:
        return ShowGesture_Response(
            ok=False, message=f"bad argument: {exc} (supported: {_SUPPORTED})"
        )
    try:
        with _state["lock"]:
            hand = _state["hand"]
            if hand is None:
                return ShowGesture_Response(
                    ok=False, message="skill not activated (no hand connection)"
                )
            _show(hand, name, hold_s, _state["cancel"])
    except _Cancelled as exc:
        return ShowGesture_Response(ok=False, message=f"cancelled: {exc}")
    except Exception as exc:  # noqa: BLE001
        log.exception("show_gesture failed")
        return ShowGesture_Response(ok=False, message=f"error: {exc}")
    return ShowGesture_Response(
        ok=True, message=f"showed '{name}' for {hold_s:g}s, then opened"
    )


# ── @finger_gesture.mcp: count 1..5 test tool ───────────────────────
@finger_gesture.mcp("robonix/skill/finger_gesture/count_to_five")
def count_to_five(req: CountToFive_Request) -> CountToFive_Response:
    """Count from 1 to 5 on the fingers: show one finger (point), two
    (peace), three, four, then five (open). After each number the hand
    immediately reopens before the next number is shown. Use this when the
    user asks the hand to count 1 2 3 4 5 or to run a finger-counting test.
    Optional `hold_s` is how long each number is held in seconds (empty = 2 s;
    capped at 10 s). Blocks until all five numbers finish and the hand is open
    again. Returns ok=true if the sequence completed."""
    try:
        hold_s = parse_hold_s(req.hold_s)
    except ValueError as exc:
        return CountToFive_Response(ok=False, message=f"bad argument: {exc}")
    shown = 0
    try:
        with _state["lock"]:
            hand = _state["hand"]
            if hand is None:
                return CountToFive_Response(
                    ok=False, message="skill not activated (no hand connection)"
                )
            for gesture in COUNT_SEQUENCE:
                _show(hand, gesture, hold_s, _state["cancel"])
                shown += 1
    except _Cancelled as exc:
        return CountToFive_Response(
            ok=False,
            message=f"cancelled after {shown}/{len(COUNT_SEQUENCE)} numbers: {exc}",
        )
    except Exception as exc:  # noqa: BLE001
        log.exception("count_to_five failed at %s", COUNT_SEQUENCE[shown])
        return CountToFive_Response(
            ok=False,
            message=f"error after {shown}/{len(COUNT_SEQUENCE)} numbers: {exc}",
        )
    return CountToFive_Response(
        ok=True,
        message=(
            f"counted 1..5 ({', '.join(COUNT_SEQUENCE)}) for {hold_s:g}s each, "
            "hand reopened after each number"
        ),
    )


# ── @finger_gesture.mcp: finger dance / capability showcase ─────────
@finger_gesture.mcp("robonix/skill/finger_gesture/finger_dance")
def finger_dance(req: FingerDance_Request) -> FingerDance_Response:
    """Make the hand do a finger dance: a rhythmic, staggered open/close wave
    across the five fingers with thumb motion for the requested duration,
    then return the hand to a safe rest pose. When the hand layout also
    reports finger sway and thumb roll groups (as the sixteen-axis LinkerHand
    L20 does), the dance animates those too, so this doubles as a capability
    showcase/test of all axes. Use this when the user asks the hand to dance,
    wiggle its fingers, or show off its dexterity. Optional `duration_s` is
    how long to dance in seconds (empty = 3 s; capped at 30 s). Blocks until
    the dance finishes and the hand is back in its rest pose. Returns ok=true
    if the dance ran to completion."""
    try:
        duration_s = parse_duration_s(req.duration_s)
    except ValueError as exc:
        return FingerDance_Response(ok=False, message=f"bad argument: {exc}")
    steps = total_steps(duration_s)
    completed = 0
    try:
        with _state["lock"]:
            hand = _state["hand"]
            if hand is None:
                return FingerDance_Response(
                    ok=False, message="skill not activated (no hand connection)"
                )
            cancel = _state["cancel"]
            primary_exc = None
            try:
                if cancel.is_set():
                    raise _Cancelled("dance interrupted by deactivate/shutdown")
                for step in range(steps):
                    hand.set_targets(frame(step, hand.pairs))
                    if cancel.wait(INTERVAL_S):
                        raise _Cancelled(
                            "dance interrupted by deactivate/shutdown"
                        )
                    completed += 1
            except BaseException as exc:  # noqa: BLE001
                primary_exc = exc
                raise
            finally:
                # Shutdown must not send motion while tearing down channels.
                if getattr(cancel, "reason", None) != "shutdown":
                    try:
                        hand.rest_hand()
                    except Exception:  # noqa: BLE001
                        if primary_exc is None:
                            raise
                        log.exception("best-effort rest_hand failed after dance error")
    except _Cancelled as exc:
        return FingerDance_Response(
            ok=False,
            message=f"cancelled after {completed}/{steps} steps: {exc}",
        )
    except Exception as exc:  # noqa: BLE001
        log.exception("finger_dance failed after %d/%d steps", completed, steps)
        return FingerDance_Response(
            ok=False,
            message=f"error after {completed}/{steps} steps: {exc}",
        )
    return FingerDance_Response(
        ok=True,
        message=f"danced for {duration_s:g}s ({steps} steps), then rested",
    )


# ── Lifecycle ────────────────────────────────────────────────────────
@finger_gesture.on_init
def init(cfg: dict):
    """REGISTERED → INACTIVE. Light: no tunable config. Don't open the hand
    yet — the user may have spawned us just to inspect the cap tree."""
    _ = cfg
    log.info("init ok")
    return Ok()


@finger_gesture.on_activate
def activate():
    """INACTIVE → ACTIVE. Discover + connect the hand primitive over gRPC.
    Returns Deferred(...) when the primitive isn't online yet — rbnx boot / the
    executor surface that and retry."""
    from finger_gesture.primitive_clients import connect_primitives

    try:
        log.info("connecting hand primitive via atlas ...")
        hand = connect_primitives(finger_gesture)
    except RuntimeError as exc:
        # Most likely the primitive is not up yet — let the framework retry.
        return Deferred(str(exc))

    with _state["lock"]:
        _state["cancel"].clear()
        _state["hand"] = hand
    log.info(
        "activated — ready for %d gestures (%d finger/type groups)",
        len(GESTURE_NAMES),
        hand.num_pairs,
    )
    return Ok()


@finger_gesture.on_deactivate
def deactivate():
    """ACTIVE → INACTIVE. Interrupt any in-flight hold, open the hand, drop
    the handle and close the channels. Idempotent."""
    _state["cancel"].interrupt("deactivate")
    with _state["lock"]:
        hand, _state["hand"] = _state["hand"], None
        if hand is not None:
            try:
                hand.open_hand()
            except Exception:  # noqa: BLE001
                log.exception("open_hand on deactivate failed")
            try:
                hand.close()
            except Exception:  # noqa: BLE001
                log.exception("closing hand channels on deactivate failed")
    log.info("deactivated")
    return Ok()


@finger_gesture.on_shutdown
def shutdown():
    """any → TERMINATED. Interrupt any in-flight hold and close channels
    (no motion)."""
    _state["cancel"].interrupt("shutdown")
    with _state["lock"]:
        hand, _state["hand"] = _state["hand"], None
        if hand is not None:
            try:
                hand.close()
            except Exception:  # noqa: BLE001
                log.exception("closing hand channels on shutdown failed")
    log.info("shutdown")
    return Ok()


def main() -> int:
    finger_gesture.run()
    return 0


if __name__ == "__main__":
    import sys

    sys.exit(main())
