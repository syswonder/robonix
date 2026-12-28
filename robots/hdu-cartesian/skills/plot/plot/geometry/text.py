"""Single-stroke text layout.

Working coordinates:
    - (0, 0) at the paper's lower-left corner
    - +X right, +Y up
    - Writing starts from the top-left corner by default
    - z_down for pen down, z_up for pen up (passed in by the caller from config/plotter.yaml)

Glyph sources (two sets, both single-stroke, sharing the same baseline):

    - Latin letters / digits: Hershey Simplex (futural), see hershey_simplex.py;
    - Chinese characters: stroke medians, see hanzi_data.py.

Each Chinese character stroke is one polyline, with a pen-up move between strokes, so the result is
single-line text, not a hollow outline. Chinese character ink height = font size, cell width is about
1.17x font size, and character spacing is fixed at CJK_TRACKING_MM.

Layout strategy (within one layout call):
    - Every line starts at origin_x_mm (default 5 mm); a line break only subtracts one line height from the baseline;
    - Overflow and non-fitting text raise exceptions during the **planning stage**, so no half-finished path is produced.

This module only performs layout and does not touch the network or files; dispatching is done by plot/main.py
through point-by-point MCS move calls on the hdu_cass_plc primitive.

"""

from __future__ import annotations

import re
from dataclasses import dataclass

from . import hanzi_data
from . import hershey_simplex as font

# ---------------------------------------------------------------------------
# Config / cursor / exceptions
# ---------------------------------------------------------------------------
# Chinese character ink is generally slightly higher than the top of uppercase letters (measured: the highest glyph reaches 0.51 units);
# this constant covers the top margin reserved by the layout.
TOP_SAFETY_UNITS = 1.0

@dataclass
class TextConfig:
    font_size_mm: float = 10.0       # Uppercase letter height (cap height); Chinese character ink height matches this value
    line_spacing: float = 1.5        # Line height = font_size_mm * line_spacing
    letter_spacing_mm: float = 0.5   # Letter spacing
    space_advance_mm: float | None = None  # Space width; None = 0.6 * font_size
    # Drawable area, supplied by the caller from config/plotter.yaml.
    work_width_mm: float = 0.0
    work_height_mm: float = 0.0
    margin_mm: float = 0.0
    origin_x_mm: float = 5.0         # Paragraph left boundary (absolute X): left edge of the glyph cell of each line's first character
    reset_y_mm: float | None = None  # Absolute Y of the text block's top edge after reset; None = paper height - margin
    # Pen heights, supplied by the caller from config/plotter.yaml.
    z_up: float = 0.0
    z_down: float = 0.0

    def validate(self) -> None:
        if self.work_width_mm <= 0 or self.work_height_mm <= 0:
            raise ValueError("Working area must be greater than 0")
        if self.font_size_mm < 2.0:
            raise ValueError(
                "Font size %.2f mm is too small: below 2 mm the stroke gap is narrower than the pen width and strokes will blur"
                % self.font_size_mm
            )
        upper = self.work_height_mm - 2.0
        if self.font_size_mm > upper:
            raise TextOverflowError(
                "Font size %.2f mm does not fit the paper height: maximum %.2f mm (paper height %.1f mm - 2 mm)"
                % (self.font_size_mm, upper, self.work_height_mm)
            )
        if self.line_spacing <= 0:
            raise ValueError("line_spacing must be greater than 0")
        if self.margin_mm < 0:
            raise ValueError("margin_mm must not be negative")
        if not (0.0 <= self.origin_x_mm <= self.work_width_mm):
            raise ValueError(
                "origin_x_mm must be within [0, %.1f], got %.1f"
                % (self.work_width_mm, self.origin_x_mm)
            )
        if self.reset_y_mm is not None and not (
            0.0 < self.reset_y_mm <= self.work_height_mm + 1e-9
        ):
            raise ValueError(
                "reset_y_mm must be within (0, %.1f], got %s"
                % (self.work_height_mm, self.reset_y_mm)
            )

    @property
    def scale(self) -> float:
        """Convert font units to mm."""
        return self.font_size_mm / font.CAP_HEIGHT_UNITS

    @property
    def line_height_mm(self) -> float:
        return self.font_size_mm * self.line_spacing

    @property
    def space_advance(self) -> float:
        if self.space_advance_mm is not None:
            return self.space_advance_mm
        return 0.6 * self.font_size_mm


@dataclass
class Cursor:
    """Current writing position (baseline coordinates, in mm)."""

    x_mm: float
    y_mm: float

    def to_dict(self) -> dict:
        return {"x_mm": self.x_mm, "y_mm": self.y_mm}


class TextOverflowError(ValueError):
    """Text exceeds the paper bounds."""


def default_cursor(cfg: TextConfig) -> Cursor:
    """Default cursor: top-left corner of the text block.

    Horizontally aligned to the left margin; vertically determined by ``reset_y_mm`` (the absolute Y of
    the text block's top edge, defaulting to the paper height — i.e. the drawable height measured in +Y from
    the paper's lower-left origin).
    The baseline sits ``(BASELINE_Y_UNITS - TOP_UNITS + TOP_SAFETY_UNITS) * scale`` below the top edge.
    """
    top_units = _TOP_UNITS
    drop = (font.BASELINE_Y_UNITS - top_units + TOP_SAFETY_UNITS) * cfg.scale
    top_y = (
        cfg.work_height_mm - cfg.margin_mm
        if cfg.reset_y_mm is None
        else cfg.reset_y_mm
    )
    return Cursor(cfg.origin_x_mm, top_y - drop)


# ---------------------------------------------------------------------------
# Glyph parsing
# ---------------------------------------------------------------------------
_STROKE_CACHE: dict[str, list[list[tuple[float, float]]]] = {}


def glyph_strokes(ch: str) -> list[list[tuple[float, float]]]:
    """Parse "M x,y L x,y ..." into a list of polylines."""
    if ch in _STROKE_CACHE:
        return _STROKE_CACHE[ch]
    if ch not in font.GLYPHS:
        raise ValueError("Unsupported character: %r (Latin/digits limited to the Hershey table; Chinese characters are in hanzi_data)" % ch)

    path = font.GLYPHS[ch][0]
    strokes: list[list[tuple[float, float]]] = []
    for part in path.split("M")[1:]:
        nums = [float(v) for v in re.findall(r"-?\d+\.?\d*", part)]
        pts = list(zip(nums[0::2], nums[1::2]))
        if len(pts) >= 2:
            strokes.append(pts)
    _STROKE_CACHE[ch] = strokes
    return strokes


# Chinese characters: character spacing fixed at 1.0 mm (added to the cell width; the pen also advances this much after the last character)
CJK_TRACKING_MM = 1.0

# Source-data cell side length (see the header comment in hanzi_data.py);
CJK_EM_UNITS = 1024.0

_CJK_STROKE_CACHE: dict[str, list[list[tuple[float, float]]]] = {}


def is_cjk(ch: str) -> bool:
    """Whether the character is in the vendored Chinese character table."""
    return ch in hanzi_data.GLYPHS


def _cjk_scale_units() -> float:
    """Convert source units to Hershey units (uniform scale).

    Makes the highest stroke in the whole font table land exactly at the Hershey cap top (y = 1),
    so Chinese character ink height = font size, matching the height of Latin uppercase letters.
    """
    return font.CAP_HEIGHT_UNITS / hanzi_data.Y_MAX


def _cjk_strokes(ch: str) -> list[list[tuple[float, float]]]:
    """Chinese character strokes (Hershey units: y down, baseline 22), one polyline per stroke."""
    if ch not in _CJK_STROKE_CACHE:
        k = _cjk_scale_units()
        strokes = []
        for part in hanzi_data.GLYPHS[ch].split("M")[1:]:
            nums = [float(v) for v in re.findall(r"-?\d+\.?\d*", part)]
            pts = list(zip(nums[0::2], nums[1::2]))
            if len(pts) >= 2:
                strokes.append(
                    [(gx * k, font.BASELINE_Y_UNITS - gy * k) for gx, gy in pts]
                )
        _CJK_STROKE_CACHE[ch] = strokes
    return _CJK_STROKE_CACHE[ch]


def _strokes(ch: str) -> list[list[tuple[float, float]]]:
    """Glyph polylines (Hershey units). Latin uses Hershey; Chinese characters use stroke medians."""
    if ch in hanzi_data.GLYPHS:
        return _cjk_strokes(ch)
    return glyph_strokes(ch)


def cjk_width_mm(cfg: TextConfig) -> float:
    """Chinese character cell width (mm) = 1024 source units converted, about 1.2x font size."""
    return CJK_EM_UNITS * _cjk_scale_units() * cfg.scale


def glyph_advance_units(ch: str) -> float:
    if ch in font.GLYPHS:
        return font.GLYPHS[ch][1] * font.ADVANCE_SCALE
    raise ValueError("Unsupported character: %r" % ch)


def glyph_advance_mm(ch: str, cfg: TextConfig) -> float:
    if ch == " ":
        return cfg.space_advance
    if ch in hanzi_data.GLYPHS:
        return cjk_width_mm(cfg) + CJK_TRACKING_MM
    return glyph_advance_units(ch) * cfg.scale + cfg.letter_spacing_mm


def _descender_units() -> float:
    max_y = font.BASELINE_Y_UNITS
    for ch in font.GLYPHS:
        for stroke in glyph_strokes(ch):
            for _, gy in stroke:
                if gy > max_y:
                    max_y = gy
    return max_y - font.BASELINE_Y_UNITS


_DESCENDER_MM_UNITS = _descender_units()


def _top_units() -> float:
    min_y = font.BASELINE_Y_UNITS
    for ch in font.GLYPHS:
        for stroke in glyph_strokes(ch):
            for _, gy in stroke:
                if gy < min_y:
                    min_y = gy
    return min_y


_TOP_UNITS = _top_units()


# ---------------------------------------------------------------------------
# Layout
# ---------------------------------------------------------------------------
def _emit_glyph(
    ch: str,
    x0: float,
    baseline: float,
    cfg: TextConfig,
    points: list[tuple[float, float, float]],
) -> None:
    scale = cfg.scale
    for stroke in _strokes(ch):
        world = [
            (x0 + gx * scale, baseline + (font.BASELINE_Y_UNITS - gy) * scale)
            for gx, gy in stroke
        ]
        points.append((world[0][0], world[0][1], cfg.z_up))
        points.append((world[0][0], world[0][1], cfg.z_down))
        for x, y in world[1:]:
            points.append((x, y, cfg.z_down))
        points.append((world[-1][0], world[-1][1], cfg.z_up))


def _iter_tokens(line: str):
    """Split a line into tokens: ("space" | "cjk" | "word", text).

    Chinese characters are one token each (line breaks allowed between any two), while Latin text is grouped into words by spaces (words are not split).
    """
    i, n = 0, len(line)
    while i < n:
        ch = line[i]
        if ch == " ":
            j = i
            while j < n and line[j] == " ":
                j += 1
            yield "space", line[i:j]
            i = j
        elif ch in hanzi_data.GLYPHS:
            yield "cjk", ch
            i += 1
        else:
            j = i
            while j < n and line[j] != " " and line[j] not in hanzi_data.GLYPHS:
                j += 1
            yield "word", line[i:j]
            i = j


def layout_text(
    text: str,
    cfg: TextConfig,
    cursor: Cursor | None = None,
) -> tuple[list[tuple[float, float, float]], Cursor]:
    """Lay out a string into trajectory points and return the new cursor.

    Automatic line wrapping is done in the planning stage; if the whole text exceeds the paper, raises ``TextOverflowError``.
    """
    cfg.validate()
    if cursor is None:
        cursor = default_cursor(cfg)

    text = text.replace("\r\n", "\n").replace("\r", "\n")
    for ch in text:
        if ch in "\n ":
            continue
        if ch in font.GLYPHS or ch in hanzi_data.GLYPHS:
            continue
        raise ValueError(
            "Unsupported character: %r (Chinese characters are limited to the %d glyphs in the table)" % (ch, len(hanzi_data.GLYPHS))
        )

    scale = cfg.scale
    min_x = cfg.origin_x_mm          # Left boundary for line starts / after wrapping
    max_x = cfg.work_width_mm - cfg.margin_mm
    min_y = cfg.margin_mm
    max_y = cfg.work_height_mm - cfg.margin_mm
    descender_mm = _DESCENDER_MM_UNITS * scale

    x = float(cursor.x_mm)
    baseline = float(cursor.y_mm)
    points: list[tuple[float, float, float]] = []

    # Paragraph left boundary: every line of this paragraph starts at the same x (when continuing writing = the x where the pen last stopped).
    # If the remaining room to the right of the cursor is less than one character, start a new line from the left margin to avoid repeated wrapping at the right edge.
    if x > max_x - cfg.font_size_mm + 1e-9:
        x = min_x
        baseline -= cfg.line_height_mm
    para_x = max(min_x, x)

    def wrap() -> None:
        nonlocal x, baseline
        x = para_x
        baseline -= cfg.line_height_mm
        if baseline - descender_mm < min_y - 1e-9:
            raise TextOverflowError(
                "Text exceeds the bottom of the paper: at least %.2f mm more height is needed"
                % (min_y - (baseline - descender_mm))
            )

    # The starting point is already past the right boundary; wrap first
    if x > max_x + 1e-9:
        wrap()

    lines = text.split("\n")
    for line_idx, line in enumerate(lines):
        for kind, token in _iter_tokens(line):
            if kind == "space":
                adv = cfg.space_advance * len(token)
                if x + adv > max_x + 1e-9 and x > 0:
                    wrap()
                else:
                    x += adv
                continue

            # Chinese character: wrap per character; start a new line if it does not fit (no spaces needed)
            if kind == "cjk":
                adv = glyph_advance_mm(token, cfg)
                if x + adv > max_x + 1e-9 and x > 0:
                    wrap()
                if x + adv > max_x + 1e-9:
                    raise TextOverflowError(
                        "Chinese character %r does not fit on a line at font size %.2f mm (max width %.2f mm)"
                        % (token, cfg.font_size_mm, max_x)
                    )
                _emit_glyph(token, x, baseline, cfg, points)
                x += adv
                continue

            # First check whether the whole word fits; if not, wrap before the word
            word_adv = sum(glyph_advance_mm(ch, cfg) for ch in token)
            if x + word_adv > max_x + 1e-9 and x > 0:
                wrap()

            for ch in token:
                adv = glyph_advance_mm(ch, cfg)

                if x + adv > max_x + 1e-9 and x > 0:
                    wrap()

                if x + adv > max_x + 1e-9:
                    raise TextOverflowError(
                        "Character %r does not fit on a line at font size %.2f mm (max width %.2f mm)"
                        % (ch, cfg.font_size_mm, max_x)
                    )

                _emit_glyph(ch, x, baseline, cfg, points)
                x += adv

        if line_idx < len(lines) - 1:
            wrap()

    if points:
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        if min(xs) < min_x - 1e-6 or max(xs) > max_x + 1e-6:
            raise TextOverflowError(
                "Text exceeds the paper X range: x=[%.3f, %.3f], allowed [%.3f, %.3f]"
                % (min(xs), max(xs), min_x, max_x)
            )
        if min(ys) < min_y - 1e-6 or max(ys) > max_y + 1e-6:
            raise TextOverflowError(
                "Text exceeds the paper Y range: y=[%.3f, %.3f], allowed [%.3f, %.3f]"
                % (min(ys), max(ys), min_y, max_y)
            )

    return points, Cursor(x, baseline)


def text_to_waypoints(
    text: str,
    cfg: TextConfig | None = None,
    cursor: Cursor | None = None,
) -> tuple[list[tuple[float, float, float]], Cursor]:
    """Convenience entry point: alias for ``layout_text``."""
    return layout_text(text, cfg or TextConfig(), cursor)
