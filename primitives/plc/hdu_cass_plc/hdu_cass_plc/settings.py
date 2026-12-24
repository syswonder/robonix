"""Parser for the workcell config (``workcell.yaml``): format and types only, no semantics.

This file lives at ``config/workcell.yaml`` in the **deployment repo root**
(the directory where ``rbnx boot`` runs); the deployment repo root also holds a
template at ``config/workcell.example.yaml``. The reasoning matches the Robonix
manual §3.4: addresses and workcell boundaries are properties of **this
machine**, not of a reusable software package.

Why not `import yaml`
-----------------------
The deliverable keeps zero third-party runtime dependencies: field machines only
have python3, and every extra dependency is one more thing that might fail to
install. So this parser only recognizes a **tiny YAML subset**: two levels,
sections plus indented key-value pairs.

    tcp:                    # top-level: section name, cannot have a value directly
      host: 192.168.0.104   # indented one level: key: value
      port: 2000
      allowed_hosts: [192.168.0.104]   # inline list, comma-separated in brackets

    workspace:
      z: [-200.0, 1270.0]


The file itself is **valid YAML** -- external tooling can `yaml.safe_load` the
same file as usual; we just don't depend on it. Conversely, things
`yaml.safe_load` can read are not readable here (multi-level nesting, inline
`{}`, anchors...); encountering them is an error, **no guessing**.

The section and key whitelist is in `SECTIONS`. A misspelled key (`prot`
written instead of `port`) must blow up: "I thought it was configured, but that
line was ignored" is the worst kind of silent failure -- a wrong address
connects to another machine, a wrong limit sends an out-of-bounds target.

Syntax/type errors always carry a **line number**; errors for a missing
required section or key may not have one.
`SettingsError` subclasses ValueError, so callers only handle one exception.
"""

from __future__ import annotations

import math
import os

# Axis order = MCS array order = get_state(MCS) position[0..5]. Do not reorder.
AXES = ("x", "y", "z", "rx", "ry", "rz")

# Section -> {key: value type}. Add new config items here; don't read the file directly in business code.
SECTIONS = {
    # PLC default target + whitelist. If the request gives target_host / target_port, the request wins.
    "tcp": {"host": "host", "port": "port", "allowed_hosts": "hosts"},
    # Workspace (Cartesian limit box, base frame). One line per axis `axis: [min, max]`; null = unrestricted.
    "workspace": dict(
        {"enabled": "bool"},
        **{name: "range" for name in AXES},
    ),
}

# Keys that must have a value in a section (the rest are optional). Missing means a config error, no default --
# a default address silently connects to some machine, a default limit silently widens the boundary.
REQUIRED = {
    # allowed_hosts is required: leaving it out means "unrestricted", and AA55 has no session isolation,
    # so any device on the subnet that accepts this frame will be driven. It must be written explicitly by a human ([] or null = unrestricted).
    "tcp": ("host", "port", "allowed_hosts"),
    "workspace": (),
}

_NULLS = ("null", "none", "~", "-")
_TRUES = ("true", "yes", "on")
_FALSES = ("false", "no", "off")


class SettingsError(ValueError):
    """The config file cannot be read. Messages carry the line number and raw content, ready to paste to the field."""


# ── Value types ─────────────────────────────────────────────────────────────
def _bool(raw: str, lineno: int, key: str) -> bool:
    low = raw.strip().lower()
    if low in _TRUES:
        return True
    if low in _FALSES:
        return False
    raise SettingsError(
        "line %d: %s must be true / false, got %r" % (lineno, key, raw.strip())
    )


def _items(raw: str, lineno: int, key: str) -> list:
    """Split `[a, b, c]` or a bare value into items (unquoted, stripped)."""
    body = raw.strip()
    if body.startswith("[") and body.endswith("]"):
        parts = body[1:-1].split(",")
    else:
        parts = [body]
    out = []
    for part in parts:
        text = part.strip()
        if len(text) >= 2 and text[0] == text[-1] and text[0] in "\"'":
            text = text[1:-1].strip()
        if text:
            out.append(text)
    return out


def _float(text: str, lineno: int, key: str, where: str = "") -> float:
    try:
        val = float(text)
    except ValueError:
        raise SettingsError(
            "line %d: %s%s must be a number, got %r" % (lineno, key, where, text)
        ) from None
    if not math.isfinite(val):
        raise SettingsError(
            "line %d: %s%s must be a finite value, got %r" % (lineno, key, where, text)
        )
    return val


def _range(raw: str, lineno: int, key: str) -> tuple:
    body = raw.strip()
    if body.lower() in _NULLS:
        return None
    if not (body.startswith("[") and body.endswith("]")):
        raise SettingsError(
            "line %d: %s must be written as [min, max] or null, got %r" % (lineno, key, raw)
        )
    parts = body[1:-1].split(",")
    if len(parts) != 2:
        raise SettingsError(
            "line %d: %s range must have exactly two numbers, got %d (%r)"
            % (lineno, key, len(parts), raw)
        )
    lo, hi = (_float(p, lineno, key) for p in parts)
    if lo > hi:
        raise SettingsError(
            "line %d: %s min %.3f is greater than max %.3f -- swapped?"
            % (lineno, key, lo, hi)
        )
    return (lo, hi)


def _host(raw: str, lineno: int, key: str) -> str:
    text = raw.strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in "\"'":
        text = text[1:-1].strip()
    if not text:
        raise SettingsError("line %d: %s cannot be empty" % (lineno, key))
    if any(ch.isspace() for ch in text):
        # An address with spaces almost certainly means unmatched quotes, not a real host.
        raise SettingsError("line %d: %s cannot contain spaces (%r)" % (lineno, key, raw.strip()))
    return text


def _port(raw: str, lineno: int, key: str) -> int:
    text = raw.strip()
    try:
        val = int(text, 10)
    except ValueError:
        raise SettingsError("line %d: %s must be an integer port, got %r" % (lineno, key, raw.strip())) from None
    if not 0 < val < 65536:
        raise SettingsError("line %d: %s must be between 1..65535, got %d" % (lineno, key, val))
    return val


def _hosts(raw: str, lineno: int, key: str) -> tuple:
    """Whitelist: an inline list `[a, b]`; a single address (without brackets) is also accepted.

    **Exact match only**, no CIDR parsing -- `192.168.0.0/24` written here is rejected
    instead of turning into "nothing can connect" at runtime.
    """
    body = raw.strip()
    if body.lower() in _NULLS:
        # Explicitly disabled. Dangerous, but better than "forgot a line and silently unrestricted": this one was written.
        return ()
    if body.startswith("[") and body.endswith("]"):
        parts = body[1:-1].split(",")
    else:
        parts = [body]

    items = []
    for part in parts:
        text = part.strip()
        if len(text) >= 2 and text[0] == text[-1] and text[0] in "\"'":
            text = text[1:-1].strip()
        if not text:
            continue
        if text.lower() in _NULLS:
            raise SettingsError(
                "line %d: %s list cannot contain null (to leave the whole item unrestricted, set the whole value to null)"
                % (lineno, key)
            )
        if any(ch.isspace() for ch in text):
            raise SettingsError(
                "line %d: %s entry %r contains spaces -- separate multiple addresses with commas, not spaces"
                % (lineno, key, text)
            )
        if "/" in text:
            raise SettingsError(
                "line %d: %s does not support CIDR (%r); the whitelist is an exact match, please list addresses one by one"
                % (lineno, key, text)
            )
        if text not in items:          # Duplicates are not an error, just dedupe
            items.append(text)
    return tuple(items)


_COERCE = {
    "bool": _bool,
    "range": _range,
    "host": _host,
    "port": _port,
    "hosts": _hosts,
}


# ── Parsing ─────────────────────────────────────────────────────────────────
def _top_level(body: str, lineno: int, seen: dict):
    """Handle a top-level `section:`. Only section names are allowed; no value may follow directly."""
    if ":" not in body:
        raise SettingsError(
            "line %d: top-level lines can only be section names, e.g. `tcp:` (got %r)" % (lineno, body)
        )
    name, rest = body.split(":", 1)
    name = name.strip().lower()
    if name in seen:
        raise SettingsError("line %d: duplicate section %s" % (lineno, name))
    if name not in SECTIONS:
        # Common mistake: writing a key at top level (the old limits file had that shape).
        for section, spec in SECTIONS.items():
            if name in spec:
                raise SettingsError(
                    "line %d: %s is a key of section %s and must be indented under `%s:`"
                    % (lineno, name, section, section)
                )
        raise SettingsError(
            "line %d: unknown section %r (only %s allowed)"
            % (lineno, name, ", ".join(SECTIONS))
        )
    if rest.strip():
        raise SettingsError(
            "line %d: %s is a section name and cannot have a value directly (%r); indent the value onto the next line"
            % (lineno, name, rest.strip())
        )
    return name


def parse(text: str) -> dict:
    """Parse file content into `{section: {key: value}}`.

    Values are converted by type: `bool` -> bool, `range` -> (min, max) or None,
    `host` -> str, `port` -> int, `hosts` -> tuple. Missing keys are not filled in
    (except `workspace.enabled`, which defaults to true); a missing key listed in
    `REQUIRED` raises an error directly.
    """
    out: dict = {}
    if text.startswith("﻿"):     # Windows Notepad adds a BOM
        text = text[1:]
    current = None                    # current section name
    lacks_section = True              # no section seen yet

    for lineno, line in enumerate(text.splitlines(), 1):
        # Values never contain '#' (addresses, numbers, true/false/null don't),
        # so stripping comments first is safe.
        cut = line.split("#", 1)[0]
        if not cut.strip():
            continue
        indented = cut[0] in " \t"
        body = cut.strip()

        if not indented:
            current = _top_level(body, lineno, out)
            out[current] = {}
            lacks_section = False
            continue

        if lacks_section:
            raise SettingsError(
                "line %d: indented lines must belong to a section (write a top-level `tcp:` first)" % lineno
            )
        if ":" not in body:
            raise SettingsError(
                "line %d: not in `key: value` form (%r)" % (lineno, line.strip())
            )
        key, raw = body.split(":", 1)
        key = key.strip().lower()
        spec = SECTIONS[current]
        if key not in spec:
            raise SettingsError(
                "line %d: unknown key %r in section %s (only %s allowed)"
                % (lineno, current, key, ", ".join(spec))
            )
        if key in out[current]:
            raise SettingsError("line %d: duplicate %s.%s" % (lineno, current, key))
        if not raw.strip():
            raise SettingsError("line %d: %s.%s has a missing value" % (lineno, current, key))
        out[current][key] = _COERCE[spec[key]](raw, lineno, key)

    for name, block in out.items():
        for key in REQUIRED.get(name, ()):
            if key not in block:
                raise SettingsError("%s section is missing %s (this item has no default)" % (name, key))
    if "workspace" in out:
        out["workspace"].setdefault("enabled", True)
    return out


def load(path: str) -> dict:
    """Read and parse the file. IO errors are wrapped as `SettingsError` too, so callers only handle one exception."""
    try:
        with open(path, "r", encoding="utf-8") as fh:
            text = fh.read()
    except OSError as exc:
        raise SettingsError("cannot read config file %s: %s" % (path, exc)) from None
    return parse(text)


def section(data: dict, name: str, source: str = "<inline>") -> dict:
    """Get a section; error if absent.

    **No empty-dict fallback**: treating "not written" as "not configured" lets a
    missing item travel all the way to runtime and become harder-to-diagnose
    failures like "empty address" or "limit is None".
    """
    try:
        return data[name]
    except KeyError:
        raise SettingsError("%s: missing %s section" % (source, name)) from None


def bool_value(value, name: str) -> bool:
    """Strictly parse a semantic boolean config value.

    Typos such as ``ture`` must fail INIT instead of silently disabling a
    safety switch (MCS support, zero-target rejection, shutdown power-off).
    """
    if isinstance(value, bool):
        return value
    if isinstance(value, int) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        token = value.strip().lower()
        if token in ("1", "true", "yes", "on"):
            return True
        if token in ("0", "false", "no", "off"):
            return False
    raise ValueError(
        "%s must be a boolean (true/false/yes/no/on/off/1/0), got %r" % (name, value)
    )


# ── Composed values ─────────────────────────────────────────────────────────
class TcpTarget:
    """PLC default target + whitelist.

    If the request gives a target, the request wins; this is "where it goes when
    not specified"; the whitelist is "who is allowed to be driven". They live
    together because they only make sense when both are correct.
    An empty tuple for `allowed_hosts` = explicitly unrestricted.
    """

    __slots__ = ("host", "port", "allowed_hosts")

    def __init__(self, host: str, port: int, allowed_hosts=()):
        self.host = host
        self.port = int(port)
        self.allowed_hosts = tuple(allowed_hosts or ())

    @property
    def endpoint(self) -> str:
        return "%s:%d" % (self.host, self.port)

    def __repr__(self) -> str:
        return "TcpTarget(%r, %d, %r)" % (self.host, self.port, self.allowed_hosts)

    def __eq__(self, other) -> bool:
        return (
            isinstance(other, TcpTarget)
            and (self.host, self.port, self.allowed_hosts)
            == (other.host, other.port, other.allowed_hosts)
        )


def tcp_target(data: dict, source: str = "<inline>") -> TcpTarget:
    """Get the tcp target from the parse result. A missing section / key is a config error."""
    block = section(data, "tcp", source)
    for key in REQUIRED["tcp"]:
        if key not in block:
            raise SettingsError("%s: tcp section is missing %s" % (source, key))
    return TcpTarget(block["host"], block["port"], block["allowed_hosts"])


def merged_allowed_hosts(tcp: TcpTarget) -> list:
    """Whitelist = the ones written in config + the default target itself.

    The default target must be merged in, otherwise the most common path of
    "not setting target_host" is blocked by its own whitelist with te=6, and the
    error message looks like the config is fine.
    An empty whitelist (`null` / `[]`) = explicitly unrestricted; keep it empty
    and don't secretly add anything.
    """
    hosts = list(tcp.allowed_hosts)
    if hosts and tcp.host not in hosts:
        hosts.append(tcp.host)
    return hosts


def transport_config(cfg: dict, tcp: TcpTarget) -> dict:
    """Legacy compatibility helper: merge TCP target/whitelist into a config dict.

    Kept for older callers and unit tests only; production code uses
    :func:`merged_allowed_hosts` plus ``tcp.port`` directly. Target, port and
    whitelist are deployment facts, not transport tuning.
    """
    out = dict(cfg)
    out["default_port"] = tcp.port
    out["allowed_hosts"] = merged_allowed_hosts(tcp)
    return out


# ── Locating the config file path ───────────────────────────────────────────
# Shape of the marker file in the deployment repo root: ``robonix_manifest*.yaml`` (including .local.yaml).
# ``rbnx boot`` only runs in such a directory, so using it as the criterion for
# "this is the deployment root" is more robust than hardcoding the ``packages/primitives/<name>`` level.
DEPLOY_MARKERS = ("robonix_manifest*.yaml",)


def find_deploy_root(start: str, max_up: int = 8):
    """Walk upward from ``start`` to find the deployment repo root; return ``None`` if not found.

    Why walk upward
    ---------------
    ``rbnx boot`` clones ``url:`` packages into ``<deploy root>/rbnx-boot/cache/<repo>/``,
    and local ``path:`` checkouts usually also sit under the deployment root;
    ``workcell.yaml`` lives in the deployment repo root.
    Looking upward for ``robonix_manifest*.yaml`` finds the same file in both
    layouts; even for a standalone package checkout outside the deployment root,
    it continues trying the environment variable, current directory and package
    root candidates.

    ``max_up`` of 8 is just a generous upper bound to avoid infinite upward
    search under abnormal directory structures.
    """
    path = os.path.abspath(start)
    for _ in range(max_up + 1):
        try:
            entries = os.listdir(path)
        except OSError:
            entries = ()
        for entry in entries:
            if entry.startswith("robonix_manifest") and entry.endswith(".yaml"):
                if os.path.isfile(os.path.join(path, entry)):
                    return path
        parent = os.path.dirname(path)
        if parent == path:          # reached the root
            break
        path = parent
    return None


def config_candidates(raw: str, pkg_root: str) -> list:
    """Resolution order for ``workcell_file``.

    1. Absolute path -> used directly;
    2. Deployment repo root (walk upward from package root for ``robonix_manifest*.yaml``);
    3. ``RBNX_INVOCATION_CWD`` (current rbnx sets it to the deployment manifest directory; older versions may set it to the package directory);
    4. Current working directory;
    5. Package root -- only for this package's own tests / offline development.

    Deployment root comes first so the same package can be reused across **different
    workcells**: changing workcells only changes the deployment repo's
    ``config/workcell.yaml``, not the package source tree.
    """
    if os.path.isabs(raw):
        return [raw]
    cands = []
    deploy_root = find_deploy_root(pkg_root)
    if deploy_root:
        cands.append(os.path.join(deploy_root, raw))
    invocation_cwd = os.environ.get("RBNX_INVOCATION_CWD", "").strip()
    if invocation_cwd:
        cands.append(os.path.join(invocation_cwd, raw))
    cands.append(os.path.abspath(raw))
    cands.append(os.path.join(pkg_root, raw))
    # Dedupe but keep order (the same path twice only makes the error message longer).
    out = []
    for path in cands:
        if path not in out:
            out.append(path)
    return out
