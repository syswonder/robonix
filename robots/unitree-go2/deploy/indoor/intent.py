"""Interpret complete indoor navigation instructions using the loaded map's names."""

import re
import unicodedata
from dataclasses import dataclass


@dataclass(frozen=True)
class Intent:
    kind: str
    names: tuple[str, ...] = ()
    through: bool = False
    preview: bool = False

    @property
    def label(self):
        if len(self.names) == 1:
            return "直达"
        return "连续途经" if self.through else "逐站到达"


def compact(text):
    return re.sub(r"\s+", "", unicodedata.normalize("NFKC", text).casefold())


def normalize(text):
    return re.sub(
        r"^(?:(?:你好|麻烦你?|请你?|帮我|我想|我要|机器狗|go2),?)+",
        "",
        compact(text).strip("。,!.;?、"),
    )


def control(text):
    """These commands must work even if the waypoint file is missing."""
    s = normalize(text)
    if re.fullmatch(
        r"(?:立即|马上|先|现在)?(?:停|停车|停止|停下|停一下|停下来|别走了|取消|结束|中止|终止|不用去了)"
        r"(?:当前|这次|本次)?的?(?:导航任务|导航|任务|行走|移动|路线|执行|前进|巡航)?(?:吧|了)?|stop|cancel",
        s,
    ):
        return Intent("stop")
    if s in ("帮助", "怎么导航", "导航帮助", "怎么用", "help"):
        return Intent("help")
    if s in ("状态", "进度", "导航状态", "任务进度", "现在到哪了", "到哪了", "status"):
        return Intent("status")
    if re.fullmatch(
        r"(?:这里|当前|本图)?(?:有哪些|查看|列出|显示|查询|看看)?(?:已保存的|已记录的)?"
        r"(?:地点|地标|位置|目标点|站点|导航点)(?:列表|有哪些|有哪几个)?|list",
        s,
    ):
        return Intent("list")
    return None


# ASR sometimes returns “一次去” for “依次去”, and interchanges 1 and 一.
# Only normalize the instruction and written digits. Never fuzzy-match names.
_DIGITS = str.maketrans("零〇一二三四五六七八九", "00123456789")
_VIA = (
    r"(?:连续通过|连续途经|连续经过|沿途经过|依次经过|依次途经|"
    r"途经点|途经|途径|经过|路过|经由|via)"
)
_GO = r"(?:导航到|导航至|导航去|前往|开往|走到|去到|到达|直达|回到|返回|带我去|带我到|去|到|回|goto|navigateto)"
_ORDER = r"(?:接下来|下1站|随后|然后|之后|接着|最后|最终|再|先|依次|按顺序|后|直接|分别)"
_PREFIX = re.compile(rf"{_VIA}|{_GO}|{_ORDER}|目标点|地点|目的地|站点|终点(?:是|为)?|在|地图上的|地图|带我")
_SEP = re.compile(r",|、|;|→|->|以及|还有|和|跟|与|并|and|then")
_TRAILING = re.compile(r"(?:停下|停车|停下来|停住|停1下|停靠|就停|结束|就可以了|谢谢|吧|1下)+")


def _places(body, saved):
    index = {}
    for name in saved:
        key = normalize_name(name)
        if key:
            index.setdefault(key, []).append(name)
    # Prefer “会议室门口” over “会议室”. Adjacent names are common in ASR.
    keys = sorted(index, key=len, reverse=True)
    result = []
    through = False
    pending = False
    rest = normalize_name(body)
    while rest:
        if result and not pending and _TRAILING.fullmatch(rest.lstrip(",、;")):
            break
        key = next((k for k in keys if rest.startswith(k)), None)
        if key:
            if len(index[key]) != 1:
                raise ValueError("地点重名，请给这几个点取不同的名字。" + "、".join(index[key]))
            result.append(index[key][0])
            rest = rest[len(key):]
            if rest.startswith("点") and re.fullmatch(r"[a-z0-9]+", key):
                rest = rest[1:]
            pending = False
            continue
        token = _PREFIX.match(rest) or (_SEP.match(rest) if result else None)
        if not token:
            raise ValueError(f"没认出「{rest}」。请使用本图的地点，发送「有哪些地点」可查看。")
        through |= re.fullmatch(_VIA, token[0]) is not None
        pending = True
        rest = rest[token.end():]
    if not result or pending:
        raise ValueError("请说全地点，例如「依次去入口、转角和房间」。")
    return tuple(result), through


def normalize_name(name):
    return compact(name).translate(_DIGITS)


def parse(text, saved):
    """Return a route or raise before any goal is sent. Names retain their exact spelling."""
    s = normalize(text)
    preview = re.match(r"^(?:只)?(?:预览|规划|查看路线|看看路线|preview)(?:一下)?(?:路线)?[:,]?", s)
    if preview:
        s = normalize(s[preview.end():])
    if s.endswith("的路线"):
        s, preview = s[:-3], True
    if compact(text).endswith("?"):
        preview = True
    s = re.sub(r"^一次(?=去|到|前往|经过|导航)", "依次", s)
    if not preview and not re.match(rf"{_GO}|{_VIA}|先|直接|分别|依次|按顺序|带我", s):
        raise ValueError("请发送完整导航指令。发送「帮助」可查看示例。")
    # “依次去三个地点：大厅、电梯、房间” also survives missing ASR punctuation.
    count = re.match(
        rf"^(?:依次|按顺序|分别)?{_GO}([两一二三四五六七八九十]|[0-9]+)个(?:地点|目标点|站点|地方)[:,]?", s
    )
    if count:
        s = s[count.end():]
    nonstop = re.search(r",?(?:(?:中途|中间)不(?:要)?停(?:车|靠|下)?|连续通过)$", s)
    if nonstop:
        s = s[:nonstop.start()]
    # A destination first, followed by a via clause, e.g. 去实验室，途中经过会议室和电梯厅.
    # A later explicit destination (“先经过…再到…”) keeps the spoken order.
    tail = re.fullmatch(rf"((?:直接)?{_GO}.+?),?(?:途中|中途)?{_VIA}(.+)", s)
    if (
        tail
        and not re.search(rf"{_GO}|最后|最终", tail[2])
        and not tail[1].endswith(("再", "然后"))
    ):
        final, _ = _places(tail[1].rstrip(","), saved)
        via, _ = _places(tail[2], saved)
        if len(final) != 1:
            raise ValueError("请明确最后一站，例如「途经入口和转角，最后到房间」。")
        return Intent("route", via + final, through=True, preview=bool(preview))
    names, through = _places(s, saved)
    if count:
        expected = int(count[1].replace("两", "2").replace("十", "10").translate(_DIGITS))
        if len(names) != expected:
            raise ValueError(f"说了 {expected} 个地点，识别到 {len(names)} 个。请再说一遍完整路线。")
    if through and len(names) < 2:
        raise ValueError("只说了途经点，请再说出终点。")
    return Intent("route", names, (through or bool(nonstop)) and len(names) > 1, bool(preview))
