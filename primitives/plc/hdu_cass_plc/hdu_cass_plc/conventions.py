"""Coordinate and unit conventions for the semantic layer.

These constants are both code facts and the source of the contract comments. Changing
them is changing the protocol, so you must also update the comments in
`capabilities/lib/hdu_cass_plc/srv/*.srv` and the package's `README.md` / `CAPABILITY.md`.

Coordinate systems
------------------
ACS (0): joint space, `dof` axes, in degrees. `dof` is given by `config.dof` in the
manifest, in the order p1..p<dof>.
MCS (1): x,y,z (mm) + rx,ry,rz (deg), base frame, fixed dimension `MCS_DIM = 6`.

The three dimensions must be kept apart
---------------------------------------
``dof``        logical dimension of ACS: how many joints the robot has. Change config
               when changing the robot.
``MCS_DIM``    logical dimension of MCS: always 6 (x,y,z,rx,ry,rz), independent of the robot.
``WIRE_DIM``   dimension of the protocol on-wire payload: always 6. PLC firmware parses
               6 int32 values, **this is a defect of the existing protocol** — both ACS
               and MCS are treated as 6-dimensional.

Therefore this layer converts in both directions:

- **Send**: pad logical values with 0 to ``WIRE_DIM`` before handing them to the PLC
  (see :func:`to_wire`).
- **Receive**: truncate the 6 values returned by the PLC to the logical dimension
  (see :func:`from_wire`).

``dof`` must not exceed ``WIRE_DIM``: a payload cannot fit into 6 int32 values;
supporting more axes requires a protocol change.

Orientation
-----------
Euler angle order xyz, rotating successively about the **fixed base axes**, i.e.

    R = Rz(rz) · Ry(ry) · Rx(rx)

equivalent to the common RPY(rx, ry, rz). Coordinate conversion (forward / inverse
kinematics) is all done in the PLC; this layer only validates length and finiteness.
"""

from __future__ import annotations

import math

# Logical dimension: MCS is always 6, regardless of the robot.
MCS_DIM = 6

# Protocol on-wire payload dimension: firmware parses 6 int32 values; ACS / MCS alike.
# Changing this value is a protocol change and must be kept in sync with the PLC firmware.
WIRE_DIM = 6

ACS = 0
MCS = 1

COORD_SYSTEM_NAMES = {ACS: "ACS", MCS: "MCS"}

POSITION_UNIT = "deg"
MCS_LINEAR_UNIT = "mm"
MCS_ANGULAR_UNIT = "deg"

EULER_ORDER = "xyz"
POSE_FRAME = "base"


def parse_coord_system(raw) -> int:
    """Decode the request's coord_system into 0/1, rejecting everything else.

    Deliberately no "unknown means ACS" fallback here: sending a Cartesian target as
    joint angles is the most serious class of error in this system; returning a
    parameter error is better than guessing.
    """
    try:
        val = int(raw)
    except (TypeError, ValueError):
        raise ValueError("coord_system must be 0(ACS) or 1(MCS), got %r" % (raw,))
    if val not in (ACS, MCS):
        raise ValueError("coord_system must be 0(ACS) or 1(MCS), got %d" % val)
    return val


MCS_TARGET_DIMS = (3, MCS_DIM)


def position(request, coord_system: int, dof: int) -> tuple:
    """Get the variable-length position from the request and validate it.

    ACS must have exactly ``dof`` values; MCS must have 3 or 6.

    3 values and 6 values have **two different meanings** under MCS (change only
    translation / also change orientation); a wrong length does not raise, it just
    does something else. Rather than letting it fall into the "pose zero-padded" path,
    reject it here.

    NaN/Inf are rejected too: they make the frame itself bad data and also defeat the
    limit check (any comparison returns False, effectively **bypassing** the limits).
    """
    raw = getattr(request, "position", None)
    if raw is None:
        raise ValueError("request is missing the position field")
    try:
        vals = tuple(float(v) for v in raw)
    except (TypeError, ValueError):
        raise ValueError("position must be a sequence of numbers, got %r" % (list(raw),))

    if coord_system == ACS:
        if len(vals) != dof:
            raise ValueError(
                "ACS target must have exactly %d joint angles (config.dof), got %d"
                % (dof, len(vals))
            )
    elif len(vals) not in MCS_TARGET_DIMS:
        raise ValueError(
            "MCS target must have 3 (x,y,z only, orientation zero-padded with 0) or %d values, got %d"
            % (MCS_DIM, len(vals))
        )

    for i, val in enumerate(vals):
        if not math.isfinite(val):
            raise ValueError("position[%d] is not a finite value: %r" % (i, val))
    return vals


def to_wire(values) -> tuple:
    """Pad logical position with 0 to the protocol wire width ``WIRE_DIM``.

    Both ACS with ``dof`` joints and MCS with only 3 translation values must be padded
    here: firmware parses the payload as 6-dimensional, and a short frame gets
    ``status=1(BAD_ARG)`` back.
    Oversized input is rejected — extra axes have no protocol slot to go in.
    """
    vals = tuple(float(v) for v in values)
    if len(vals) > WIRE_DIM:
        raise ValueError(
            "position has %d dimensions, exceeding protocol wire width %d; cannot encode"
            % (len(vals), WIRE_DIM)
        )
    return vals + (0.0,) * (WIRE_DIM - len(vals))


def from_wire(values, dim: int) -> tuple:
    """Truncate the on-wire position returned by the PLC to logical dimension ``dim``."""
    vals = tuple(float(v) for v in values)
    return vals[:dim]


def describe(coord_system: int, values, dof: int | None = None) -> str:
    """One-line description for logging.

    When ``dof`` is None, ACS prints the actual length given (for unit tests / debugging);
    production paths should pass the configured ``dof``. When MCS gives only 3 values,
    mark "orientation zero-padded".
    """
    if coord_system == MCS:
        vals = tuple(values)
        text = "MCS x=%.3f y=%.3f z=%.3f" % vals[:3]
        if len(vals) >= MCS_DIM:
            text += " rx=%.3f ry=%.3f rz=%.3f" % vals[3:MCS_DIM]
        else:
            text += " (orientation omitted, zero-padded with 0)"
        return text + " (mm,deg)"

    vals = tuple(values)
    n = len(vals) if dof is None else min(dof, len(vals))
    return "ACS " + " ".join("%.3f" % v for v in vals[:n]) + " (deg)"
