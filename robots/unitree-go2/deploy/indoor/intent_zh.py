# SPDX-License-Identifier: MulanPSL-2.0
"""Client vocabulary, recognizer patterns and feedback for Mandarin routes."""

import re

DIRECT = "直达"
THROUGH = "连续途经"
STATIONS = "逐站到达"
SALUTATION = re.compile(r"^(?:(?:你好|麻烦你?|请你?|帮我|我想|我要|机器狗|go2),?)+")
PUNCTUATION = "。,!.;?、"
STOP = re.compile(
    r"(?:立即|马上|先|现在)?(?:停|停车|停止|停下|停一下|停下来|别走了|取消|结束|中止|终止|不用去了)"
    r"(?:当前|这次|本次)?的?(?:导航任务|导航|任务|行走|移动|路线|执行|前进|巡航)?(?:吧|了)?|stop|cancel"
)
HELP = ("帮助", "怎么导航", "导航帮助", "怎么用", "help")
STATUS = ("状态", "进度", "导航状态", "任务进度", "现在到哪了", "到哪了", "status")
LIST = re.compile(
    r"(?:这里|当前|本图)?(?:有哪些|查看|列出|显示|查询|看看)?(?:已保存的|已记录的)?"
    r"(?:地点|地标|位置|目标点|站点|导航点)(?:列表|有哪些|有哪几个)?|list"
)

# Normalize written digits in names, but keep exact matches.
DIGITS = str.maketrans("零〇一二三四五六七八九", "00123456789")
VIA = (
    r"(?:连续通过|连续途经|连续经过|沿途经过|依次经过|依次途经|"
    r"途经点|途经|途径|经过|路过|经由|via)"
)
GO = r"(?:导航到|导航至|导航去|前往|开往|走到|去到|到达|直达|回到|返回|带我去|带我到|去|到|回|goto|navigateto)"
ORDER = r"(?:接下来|下1站|随后|然后|之后|接着|最后|最终|再|先|依次|按顺序|后|直接|分别)"
PREFIX = re.compile(rf"{VIA}|{GO}|{ORDER}|目标点|地点|目的地|站点|终点(?:是|为)?|在|地图上的|地图|带我")
SEP = re.compile(r",|、|;|→|->|以及|还有|和|跟|与|并|and|then")
TRAILING = re.compile(r"(?:停下|停车|停下来|停住|停1下|停靠|就停|结束|就可以了|谢谢|吧|1下)+")
DELIMITERS = ",、;"
POINT_SUFFIX = "点"
PREVIEW = re.compile(r"^(?:只)?(?:预览|规划|查看路线|看看路线|preview)(?:一下)?(?:路线)?[:,]?")
ROUTE_SUFFIX = "的路线"
# Speech recognition may confuse the words for "once" and "in order".
ASR_ORDER = re.compile(r"^一次(?=去|到|前往|经过|导航)")
IN_ORDER = "依次"
COMMAND = re.compile(rf"{GO}|{VIA}|先|直接|分别|依次|按顺序|带我")
COUNT = re.compile(
    rf"^(?:依次|按顺序|分别)?{GO}([两一二三四五六七八九十]|[0-9]+)个(?:地点|目标点|站点|地方)[:,]?"
)
COUNT_DIGITS = {**DIGITS, ord("两"): "2", ord("十"): "10"}
NONSTOP = re.compile(r",?(?:(?:中途|中间)不(?:要)?停(?:车|靠|下)?|连续通过)$")
DESTINATION_FIRST = re.compile(rf"((?:直接)?{GO}.+?),?(?:途中|中途)?{VIA}(.+)")
EXPLICIT_END = re.compile(rf"{GO}|最后|最终")
CONJUNCTIONS = ("再", "然后")

DUPLICATE = "地点重名，请给这几个点取不同的名字。"
SEPARATOR = "、"
UNKNOWN = "没认出「{}」。请使用本图的地点，发送「有哪些地点」可查看。"
MISSING_PLACE = "请说全地点，例如「依次去入口、转角和房间」。"
INCOMPLETE = "请发送完整导航指令。发送「帮助」可查看示例。"
UNCLEAR_END = "请明确最后一站，例如「途经入口和转角，最后到房间」。"
WRONG_COUNT = "说了 {} 个地点，识别到 {} 个。请再说一遍完整路线。"
MISSING_END = "只说了途经点，请再说出终点。"
