# SPDX-License-Identifier: MIT
"""tour_guide — exhibition hall tour guide skill.

Four MCP tools:
- list_areas(): returns the list of `{area, coordinate}` stops in tour order; the model plans the route from it.
- introduce(area): returns that area's narration; the caller (pilot / model) plays it to the user verbatim.
  The skill has no cursor and does not remember "which stop we are on": areas are independent, and their order is in the
  deployment manifest's `config.areas` (the single source of truth for the area list); the model decides how to walk.
- kb_search(query): local knowledge base query (Zhejiang Peking University Information Technology Institute official
  website knowledge base), returning confidence + query content; implementation in kb.py / rag.py.
- search(query): web search, used when a visitor asks something beyond the narration; implementation in websearch.py.
  Use it as a supplement when the local knowledge base has low confidence or no results.

Narration is not code but venue data: it lives in `config.areas` of robonix_manifest.yaml and is parsed and validated
by `on_init` — changing the script means changing config, not this file. Each item is a whole
`{area, coordinate, narration}` group: validation runs per group, and any invalid group is dropped without leaving
mismatched parallel arrays; CMD_INIT fails only when no group is valid.
"""
import logging
from dataclasses import dataclass

from robonix_api import Skill, Ok, Err

from . import kb, websearch

tour_guide = Skill(id="tour_guide", namespace="robonix/skill/tour_guide")

# Codegen output: the typed dataclasses derived from
# capabilities/lib/tour_guide/{srv,msg}/*. Available after
# `rbnx codegen --mcp` runs.
from tour_guide_mcp import (  # noqa: E402
    AreaPoint,
    IntroduceArea_Request,
    IntroduceArea_Response,
    KbSearch_Request,
    KbSearch_Response,
    ListAreas_Request,
    ListAreas_Response,
    WebSearch_Request,
    WebSearch_Response,
)


@dataclass
class TourArea:
    """Internal representation of one stop — never split into parallel arrays.

    This is storage, not a contract: `config.areas` is validated into these
    groups as a whole, and `list_areas()` projects only `area` + `coordinate`
    out of them. The narration stays inside the skill and is served one stop
    at a time by `introduce()`.
    """
    area: str
    coordinate: list
    narration: str

log = logging.getLogger("tour_guide")
logging.basicConfig(level=logging.INFO, format="[tour_guide] %(levelname)s %(message)s")


# What a call that arrives before the executor has activated the skill gets.
# The executor activates lazily on the first MCP call, so this is a race, not
# a fault.
NOT_ACTIVE_TEXT = "(skill not yet activated)"

# What a caller that names an area the script doesn't have gets back. The
# names are `config.areas`' to list, not the tool's: echoing them here would
# make a mistyped call look like a successful listing.
UNKNOWN_AREA_TEXT = "(no such area)"


# ── module state populated by lifecycle handlers ─────────────────────
# `areas` survives deactivate: it is config, not a heavy resource, and there
# is no re-init to reload it from.
_state = {
    "areas": [],      # filled by on_init — config.areas is required
    "active": False,
}


def _validate_areas(raw) -> "list[TourArea]":
    """Normalize `config.areas` into whole `{area, coordinate, narration}` groups.

    Each entry is validated as one unit — a bad entry must not leave a name
    without its narration, or a narration without its coordinate. An entry
    that fails any check is dropped with a warning and the rest of the route
    stays usable; only an empty result fails CMD_INIT.

    Dropped entries are logged by index and area name, so a venue script that
    lost a stop is visible in the boot log instead of silently missing.
    """
    if not isinstance(raw, list):
        return []
    areas = []
    seen = set()
    for i, item in enumerate(raw):
        if not isinstance(item, dict):
            log.warning("config.areas[%d] dropped: not a mapping", i)
            continue
        area = str(item.get("area") or "").strip()
        narration = str(item.get("narration") or "").strip()
        coord = item.get("coordinate")
        if not area or not narration:
            log.warning("config.areas[%d] dropped: needs non-blank area and narration", i)
            continue
        if not isinstance(coord, (list, tuple)) or len(coord) != 3 or not all(
            isinstance(v, (int, float)) for v in coord
        ):
            log.warning(
                "config.areas[%d] (%s) dropped: coordinate must be three numbers "
                "(x, y, yaw), got %r", i, area, coord,
            )
            continue
        if area in seen:
            log.warning("config.areas[%d] dropped: duplicate area %r", i, area)
            continue
        seen.add(area)
        areas.append(
            TourArea(
                area=area,
                coordinate=[float(v) for v in coord],
                narration=narration,
            )
        )
    return areas


# ── @tour_guide.mcp: the actual LLM-callable tools ───────────────────────
# Description for pilot's tool-picker comes from the docstring.
# Pilot uses it verbatim when deciding whether to dispatch this skill.
@tour_guide.mcp("robonix/skill/tour_guide/introduce")
def introduce(req: IntroduceArea_Request) -> IntroduceArea_Response:
    """Tour guide skill: given an area name, return that area's narration; the caller plays it to the user verbatim.

    Each call covers one area; the area list, order, and coordinates are in the deployment manifest's
    `skill.tour_guide.config.areas`. There is no persistent state, so the same area can be introduced repeatedly.
    """
    # if not _state["active"]:
    #    return IntroduceArea_Response(narration=NOT_ACTIVE_TEXT)

    # Exact name match, trimmed only: the name IS the calling key, and
    # config.areas lists it, so a caller has no other spelling to guess at.
    log.info("introduce(area=%r)", req.area)
    key = (req.area or "").strip()
    area = next((a for a in _state["areas"] if a.area == key), None)
    return IntroduceArea_Response(
        narration=area.narration if area else UNKNOWN_AREA_TEXT
    )


@tour_guide.mcp("robonix/skill/tour_guide/list_areas")
def list_areas(req: ListAreas_Request) -> ListAreas_Response:
    """Get the tour area list: return the area names and coordinates of all stops in tour order.

    Returns an `areas` list whose order is the tour order; each item is `{area, coordinate}`,
    where `area` can be passed directly as introduce(area=<area name>),
    and `coordinate` is `[x, y, yaw]`. Narration is not returned here; introduce() provides it.
    The list comes from the deployment manifest's `config.areas`; this tool only reads it out.
    """
    areas = _state["areas"]
    log.info("list_areas() -> %d areas", len(areas))
    return ListAreas_Response(
        areas=[AreaPoint(area=a.area, coordinate=a.coordinate) for a in areas]
    )


@tour_guide.mcp("robonix/skill/tour_guide/kb_search")
def kb_search(req: KbSearch_Request) -> KbSearch_Response:
    """Local knowledge base query: search the official website knowledge base of the Zhejiang Peking University Information Technology Institute, returning confidence and retrieved content.

    The knowledge base contains institute overview, research centers and labs, chief scientists, joint labs, innovation platforms,
    business incubators and partner companies, recruitment information, past years' news, etc. When visitors ask questions beyond the narration during a tour,
    prefer this tool; it works offline and is fast.

    Returned fields:
    - confidence: confidence from 0 to 1. >= 0.45 means a good local knowledge base hit; answer directly from content
      in a conversational tour-guide tone, without reading the original text aloud.
    - confidence < 0.45 means local knowledge base coverage is insufficient; do not force an answer; use search(query) for web search instead.
    - content: retrieved original knowledge base snippets (with source title/date/link), used only to compose the answer; do not output the original text.

    Query suggestions:
    - Full sentences work best (e.g. "What are the institute's chief scientists?").
    - When low confidence is returned, try different keywords and call this tool again; if still low, use search().
    """
    query = (req.query or "").strip()
    if not query:
        return KbSearch_Response(confidence=0.0, content="(empty query)")

    log.info("kb_search(query=%r, threshold=%.2f)", query, kb.threshold())
    try:
        confidence, content = kb.query(query)
    except Exception as e:
        log.warning("kb_search failed: %s", e)
        return KbSearch_Response(
            confidence=0.0, content=f"(local knowledge base query failed: {type(e).__name__})"
        )

    return KbSearch_Response(confidence=confidence, content=content)


@tour_guide.mcp("robonix/skill/tour_guide/search")
def search(req: WebSearch_Request) -> WebSearch_Response:
    """Web search: when a visitor asks something beyond the narration, pass query keywords and return the most relevant search results (title/link/snippet).

    The tour flow itself does not depend on this tool; call it only when supplementary material (institutions/technology/people/events, etc.) is needed,
    then paraphrase the results in your own words for the visitor; do not read the formatted output aloud.

    Answer style (important):
    - Answer in a conversational tour-guide tone, like chatting face to face with a visitor; avoid written style and do not read the search-result format.
    - State the conclusion directly in one or two sentences; do not output long analysis, reasoning, or raw search results.

    Query suggestions:
    - Prefer the official full names of institutions/things over abbreviations.
    - If a single word does not search well, split it into multiple independent keywords, search separately, then cross-check.
    """
    query = (req.query or "").strip()
    if not query:
        return WebSearch_Response(results="(empty query)")

    log.info("search(query=%r, backend=%s)", query, websearch.backend())
    try:
        results = websearch.do_search(query)
    except Exception as e:
        log.warning("search failed: %s", e)
        return WebSearch_Response(results=f"(search failed: {type(e).__name__})")

    return WebSearch_Response(results=websearch.format_results(results))


# ── Lifecycle ────────────────────────────────────────────────────────
@tour_guide.on_init
def init(cfg: dict):
    """REGISTERED → INACTIVE. Parse and validate `config.areas` — the tour
    script is venue data, so this is where a mis-provisioned venue fails,
    before any call can reach a user. Individual bad entries are dropped by
    `_validate_areas`; CMD_INIT only fails when no entry survives."""
    areas = _validate_areas(cfg.get("areas"))
    if not areas:
        log.error("init failed: config.areas has no valid {area, coordinate, narration} entry")
        return Err("config.areas has no valid {area, coordinate, narration} entry")

    _state["areas"] = areas
    websearch.configure(cfg)
    kb.configure(cfg)
    log.info("init ok: %d valid areas", len(areas))
    return Ok()


@tour_guide.on_activate
def activate():
    """INACTIVE → ACTIVE. Where a real skill loads models and opens hardware;
    triggered by the executor lazily on the first MCP call."""
    _state["active"] = True
    return Ok()


@tour_guide.on_deactivate
def deactivate():
    """ACTIVE → INACTIVE. Keeps the config, drops the rest; a follow-up MCP
    call re-activates."""
    _state["active"] = False
    return Ok()


@tour_guide.on_shutdown
def shutdown():
    """any → TERMINATED. Last-chance cleanup."""
    websearch.close()
    kb.close()
    return Ok()


def main() -> int:
    tour_guide.run()
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
