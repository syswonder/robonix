"""Number words and distance expressions recognized by the follow provider."""

import re

DECIMAL = "点"
DIGITS = {
    "零": 0,
    "〇": 0,
    "一": 1,
    "二": 2,
    "两": 2,
    "三": 3,
    "四": 4,
    "五": 5,
    "六": 6,
    "七": 7,
    "八": 8,
    "九": 9,
}
UNITS = {"十": 10, "百": 100}
NUMBER = r"(?:\d+(?:\.\d+)?|[零〇一二两三四五六七八九十百]+(?:点[零〇一二两三四五六七八九]+)?)"
TRAILING_PUNCTUATION = " ,，。.!！?？、;；:：'\"“”‘’"

SET_PATTERNS = tuple(
    re.compile(pattern)
    for pattern in (
        rf"^(?:请)?(?:把)?(?:跟随)?距离(?:设为|设置为|设定为|调到|调整到)(?P<number>{NUMBER})米$",
        rf"^(?:请)?(?:保持|固定|设为|设置为|设定为)(?P<number>{NUMBER})米(?:的)?(?:跟随)?(?:距离)?$",
        rf"^(?:请)?(?:跟我|离我)保持(?P<number>{NUMBER})米(?:的)?距离$",
    )
)
FARTHER_PATTERN = re.compile(r"^(?:请)?(?:再)?离我远(?:一)?点(?:儿)?$")
CLOSER_PATTERN = re.compile(
    r"^(?:请)?(?:再)?(?:靠近我|向我靠近|靠我近|靠近)(?:一)?点(?:儿)?$"
)
