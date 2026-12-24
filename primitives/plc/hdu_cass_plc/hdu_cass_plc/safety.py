"""Safety boundary of the semantic layer: workspace (Cartesian box limits), checked **before sending**.

Why in the semantic layer
-------------------------
The PLC itself rejects "unreachable" targets (returning `plc_status=2`) and rejects
joint travel violations, but **"reachable and legal, just going to hit something at the
workcell" is a completely normal motion to the PLC**. What is on the work surface, how
tall the fixture is, whether a cable will get pulled — only the layer that knows the
site layout can decide that, so the Cartesian box can only be judged here. It should
block earlier than joint limits, because blocking before the frame is sent leaves the
axis group completely still.

Judges only MCS targets
-----------------------
This layer **does no kinematic computation**: ACS (joint angle) targets are passed
through to the PLC as-is and judged by the PLC's joint limits; the workspace box only
applies to MCS (Cartesian) targets.

This boundary is deliberately drawn here: converting joint angles to a Cartesian pose
would require replicating the machine parameters (DH / tool length / axis directions)
in this layer; if a parameter is wrong, the box shifts as a whole and "looks like just
a limit bug". This layer cannot take on that responsibility, so rather than judge one
fewer coordinate system, it avoids a forward kinematics that would drift from the real
machine. To constrain joint angles, use the PLC-side joint limits.

Boundary semantics
------------------
Closed interval `[min, max]`: `min <= v <= max` passes. **Being equal to the boundary
is compliant** — the boundary is exactly the number the file author wrote; whether
"-200 counts or not" should not be hidden in code. To leave margin, write the lower
bound as -190 rather than relying on an implicit epsilon in the implementation.
Writing `null` for an axis means that axis is not judged.

Judges only "the components the caller actually specified"
-----------------------------------------------------------
When MCS gives only 3 values, orientation is zero-padded with 0; those 3 orientation
axes do not participate in the check. Otherwise, once orientation limits are narrowed,
even a translation-only request like "lift up 10 mm" would be blocked by the padded 0.

Where the data comes from
-------------------------
The `workspace` section of `config/workcell.yaml` at the deployment repo root, parsed
by `settings.load` into a dict and passed to `McsLimits.from_section`. No file IO here,
and no knowledge of YAML — the criteria and the format are separate, so each half can
be unit-tested on its own.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import conventions as conv
from . import settings


class LimitViolation(ValueError):
    """Target outside the workspace. Subclasses ValueError; callers can treat it as "rejected before sending"."""

    def __init__(self, violations, origin: str):
        # violations: [(axis name, target value, lower bound, upper bound)]
        self.violations = tuple(violations)
        self.origin = origin
        parts = [
            "%s=%.3f not in [%.3f, %.3f]" % (axis, val, lo, hi)
            for axis, val, lo, hi in self.violations
        ]
        super().__init__(
            "target outside workspace (%s): %s. No frame sent; axis group did not move."
            % (origin, "; ".join(parts))
        )

    def detail(self) -> str:
        """Short one-line description for contract fields (no "no frame sent" wording)."""
        return "; ".join(
            "%s=%.3f not in [%.3f, %.3f]" % (axis, val, lo, hi)
            for axis, val, lo, hi in self.violations
        )


@dataclass(frozen=True)
class McsLimits:
    """Workspace (Cartesian box) of one machine. `axes[i]` corresponds to `settings.AXES[i]`."""

    enabled: bool
    axes: tuple            # MCS_DIM entries, each None or (min, max)
    source: str            # which config it came from, only used for logging

    # ── construction ──────────────────────────────────────────────────────
    @staticmethod
    def from_section(data: dict, source: str = "<inline>") -> "McsLimits":
        """Build an instance from the parsed `workspace` section. Missing axes = unbounded, no defaults filled in."""
        return McsLimits(
            enabled=bool(data.get("enabled", True)),
            axes=tuple(data.get(name) for name in settings.AXES),
            source=source,
        )

    # ── queries ───────────────────────────────────────────────────────────
    @property
    def active(self) -> bool:
        """Only takes effect if some axis is actually bounded — an all-null box is no box."""
        return self.enabled and any(bound is not None for bound in self.axes)

    def bounds(self, index: int):
        return self.axes[index]

    def describe(self) -> str:
        if not self.enabled:
            return "disabled (enabled: false, %s)" % self.source
        rows = []
        for name, bound in zip(settings.AXES, self.axes):
            if bound is None:
                continue
            rows.append("%s[%.1f,%.1f]" % (name, bound[0], bound[1]))
        if not rows:
            return "disabled (all axes are null, %s)" % self.source
        return "%s (%s)" % (" ".join(rows), self.source)

    # ── criteria ──────────────────────────────────────────────────────────
    @staticmethod
    def command_dims(coord_system: int, given: int):
        """Which components to judge; return ``None`` means this request is not judged by this layer.

        MCS judges as many components as given: 3 → translation only; 6 → all.
        ACS is not judged: this layer has no local forward kinematics; joint angles are
        passed to the PLC as-is.
        """
        if coord_system != conv.MCS:
            return None
        if given >= conv.MCS_DIM:
            return tuple(range(conv.MCS_DIM))
        return tuple(range(given))

    def _as_mcs(self, coord_system: int, values) -> tuple:
        """Pad an MCS target to an MCS_DIM-dimensional pose; ACS targets are not converted here."""
        if coord_system != conv.MCS:
            raise ValueError("workspace only judges MCS targets, got coordinate system %r" % (coord_system,))
        if len(values) != conv.MCS_DIM:
            raise ValueError(
                "MCS target must be padded to %d dimensions to check limits, got %d dimensions"
                % (conv.MCS_DIM, len(values))
            )
        return tuple(float(v) for v in values)

    def check(self, coord_system: int, values, dims=None) -> None:
        """Raise `LimitViolation` if out of bounds; return silently otherwise. Call must happen before sending.

        ACS targets pass directly (see module docs: this layer does no kinematic conversion).
        """
        if not self.enabled:
            return
        if coord_system not in (conv.ACS, conv.MCS):
            raise ValueError("unknown coordinate system: %r" % (coord_system,))
        judged = self.command_dims(coord_system, len(values)) if dims is None else dims
        if judged is None:
            return
        pose = self._as_mcs(coord_system, values)
        origin = "MCS target"

        bad = []
        for i in judged:
            bound = self.axes[i]
            if bound is None:
                continue
            val = pose[i]
            if not math.isfinite(val):
                raise ValueError(
                    "%s %s is not a finite value (%r), cannot check limits"
                    % (origin, settings.AXES[i], val)
                )
            lo, hi = bound
            if val < lo or val > hi:
                bad.append((settings.AXES[i], val, lo, hi))
        if bad:
            raise LimitViolation(bad, origin)


def empty() -> McsLimits:
    """An instance with no limits. For unit tests and the "enabled: false in file" path."""
    return McsLimits(enabled=False, axes=(None,) * conv.MCS_DIM, source="<disabled>")
