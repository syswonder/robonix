# SPDX-License-Identifier: MIT
"""tour_guide — 展厅导览技能.

四个 MCP 工具:
- list_areas(): 按导览顺序返回 `{area, coordinate}` 站点列表, 模型据此规划路线。
- introduce(area): 返回该区域的介绍文案, 调用方(pilot / 模型)原样播报给用户。
  技能没有游标, 也不记得"讲到第几站": 区域之间相互独立, 顺序写在部署 manifest 的
  `config.areas` 里(区域清单的唯一来源), 由模型决定怎么走。
- kb_search(query): 本地知识库查询(北大信研院官网知识库), 返回置信度 + 查询内容;
  实现见 kb.py / rag.py。
- search(query): 联网搜索, 游客问到讲解词以外的问题时使用; 实现见 websearch.py。
  本地知识库置信度低或查不到时再用它补充。

介绍文案不是代码, 是场地数据: 放在 robonix_manifest.yaml 的 `config.areas`,
由 `on_init` 解析校验 —— 换一段串词是改配置, 不是改这个文件. 每一项是一个
`{area, coordinate, narration}` 整体: 校验按整组做, 不合格的那一组丢弃,
不会留下一堆对不齐的并行数组; 一组都不合格才让 CMD_INIT 失败.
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
UNKNOWN_AREA_TEXT = "(没有这个区域)"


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
    """导览技能: 传入区域名, 返回该区域的介绍文案, 由调用方原样播报给用户.

    一次调用只讲一个区域; 区域清单、顺序和坐标见部署 manifest 的
    `skill.tour_guide.config.areas`. 没有持久化状态, 同一区域可以重复讲.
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
    """获取导览区域清单: 按导览顺序返回所有站点的区域名和坐标.

    返回 `areas` 列表, 顺序即导览顺序; 每一项是 `{area, coordinate}`,
    其中 `area` 可直接作为 introduce(area=<区域名>) 的入参,
    `coordinate` 是 `[x, y, yaw]`. 讲解词不在这里返回, 由 introduce() 提供.
    清单来自部署 manifest 的 `config.areas`, 本工具只是把它读出来.
    """
    areas = _state["areas"]
    log.info("list_areas() -> %d areas", len(areas))
    return ListAreas_Response(
        areas=[AreaPoint(area=a.area, coordinate=a.coordinate) for a in areas]
    )


@tour_guide.mcp("robonix/skill/tour_guide/kb_search")
def kb_search(req: KbSearch_Request) -> KbSearch_Response:
    """本地知识库查询: 在浙江省北大信息技术高等研究院(北大信研院)官网知识库中检索, 返回置信度和查询到的内容.

    知识库包含研究院概况、研究中心与实验室、首席科学家、联合实验室、创新平台、
    创业园与合作企业、招聘信息、历年新闻等. 导览中游客问到讲解词以外的问题时,
    优先调用本工具; 它不联网、速度快.

    返回字段:
    - confidence: 0~1 的置信度. >= 0.45 说明本地知识库命中较好, 直接根据 content
      用口语化的讲解语气回答, 不要照念原文.
    - confidence < 0.45 说明本地知识库覆盖不足, 不要硬答, 改用 search(query) 联网搜索.
    - content: 检索到的知识库原文片段(含来源标题/日期/链接), 仅用于组织答案, 不要输出原文.

    查询建议:
    - 用完整问句效果好(如「研究院的首席科学家有哪些」).
    - 返回低置信度时, 可换关键词再调用一次本工具, 仍低再用 search().
    """
    query = (req.query or "").strip()
    if not query:
        return KbSearch_Response(confidence=0.0, content="(查询为空)")

    log.info("kb_search(query=%r, threshold=%.2f)", query, kb.threshold())
    try:
        confidence, content = kb.query(query)
    except Exception as e:
        log.warning("kb_search failed: %s", e)
        return KbSearch_Response(
            confidence=0.0, content=f"(本地知识库查询失败: {type(e).__name__})"
        )

    return KbSearch_Response(confidence=confidence, content=content)


@tour_guide.mcp("robonix/skill/tour_guide/search")
def search(req: WebSearch_Request) -> WebSearch_Response:
    """联网搜索: 游客问到讲解词以外的问题时, 传入查询关键词, 返回最相关的若干条搜索结果(标题/链接/摘要).

    导览流程本身不依赖本工具; 只在需要补充资料(机构/技术/人物/活动等)时调用,
    然后把结果用自己的话转述给游客, 不要照着格式化结果念.

    回答风格(重要):
    - 用口语化的讲解语气回答, 像面对面和游客聊天, 不要书面语、不要念搜索结果的格式.
    - 直接说结论, 一两句话说清答案; 大段分析、推理过程和搜索结果原文都不要输出.

    查询建议:
    - 优先用机构/事物的官方全称, 不要用简称.
    - 单个词搜不准时, 拆成多个独立关键词分别搜索, 再交叉比对.
    """
    query = (req.query or "").strip()
    if not query:
        return WebSearch_Response(results="(查询为空)")

    log.info("search(query=%r, backend=%s)", query, websearch.backend())
    try:
        results = websearch.do_search(query)
    except Exception as e:
        log.warning("search failed: %s", e)
        return WebSearch_Response(results=f"(搜索失败: {type(e).__name__})")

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
