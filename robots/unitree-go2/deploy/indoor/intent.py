"""Interpret complete indoor navigation instructions using the loaded map's names."""

import re
import unicodedata
from dataclasses import dataclass

import intent_zh as zh


@dataclass(frozen=True)
class Intent:
    kind: str
    names: tuple[str, ...] = ()
    through: bool = False
    preview: bool = False

    @property
    def label(self):
        if len(self.names) == 1:
            return zh.DIRECT
        return zh.THROUGH if self.through else zh.STATIONS


def compact(text):
    return re.sub(r"\s+", "", unicodedata.normalize("NFKC", text).casefold())


def normalize(text):
    return zh.SALUTATION.sub("", compact(text).strip(zh.PUNCTUATION))


def control(text):
    """These commands must work even if the waypoint file is missing."""
    s = normalize(text)
    if zh.STOP.fullmatch(s):
        return Intent("stop")
    if s in zh.HELP:
        return Intent("help")
    if s in zh.STATUS:
        return Intent("status")
    if zh.LIST.fullmatch(s):
        return Intent("list")
    return None


def _places(body, saved):
    index = {}
    for name in saved:
        key = normalize_name(name)
        if key:
            index.setdefault(key, []).append(name)
    # Prefer the longest exact prefix. Adjacent names are common in ASR.
    keys = sorted(index, key=len, reverse=True)
    result = []
    through = False
    pending = False
    rest = normalize_name(body)
    while rest:
        if result and not pending and zh.TRAILING.fullmatch(rest.lstrip(zh.DELIMITERS)):
            break
        key = next((k for k in keys if rest.startswith(k)), None)
        if key:
            if len(index[key]) != 1:
                raise ValueError(zh.DUPLICATE + zh.SEPARATOR.join(index[key]))
            result.append(index[key][0])
            rest = rest[len(key):]
            if rest.startswith(zh.POINT_SUFFIX) and re.fullmatch(r"[a-z0-9]+", key):
                rest = rest[len(zh.POINT_SUFFIX):]
            pending = False
            continue
        token = zh.PREFIX.match(rest) or (zh.SEP.match(rest) if result else None)
        if not token:
            raise ValueError(zh.UNKNOWN.format(rest))
        through |= re.fullmatch(zh.VIA, token[0]) is not None
        pending = True
        rest = rest[token.end():]
    if not result or pending:
        raise ValueError(zh.MISSING_PLACE)
    return tuple(result), through


def normalize_name(name):
    return compact(name).translate(zh.DIGITS)


def parse(text, saved):
    """Return a route or raise before any goal is sent. Names retain their exact spelling."""
    s = normalize(text)
    preview = zh.PREVIEW.match(s)
    if preview:
        s = normalize(s[preview.end():])
    if s.endswith(zh.ROUTE_SUFFIX):
        s, preview = s[:-len(zh.ROUTE_SUFFIX)], True
    if compact(text).endswith("?"):
        preview = True
    s = zh.ASR_ORDER.sub(zh.IN_ORDER, s)
    if not preview and not zh.COMMAND.match(s):
        raise ValueError(zh.INCOMPLETE)
    # Keep the requested number of stops even if ASR omits punctuation.
    count = zh.COUNT.match(s)
    if count:
        s = s[count.end():]
    nonstop = zh.NONSTOP.search(s)
    if nonstop:
        s = s[:nonstop.start()]
    # Move a leading destination after the via clause only when it is the
    # sole destination. A later explicit destination keeps the spoken order.
    tail = zh.DESTINATION_FIRST.fullmatch(s)
    if (
        tail
        and not zh.EXPLICIT_END.search(tail[2])
        and not tail[1].endswith(zh.CONJUNCTIONS)
    ):
        final, _ = _places(tail[1].rstrip(","), saved)
        via, _ = _places(tail[2], saved)
        if len(final) != 1:
            raise ValueError(zh.UNCLEAR_END)
        return Intent("route", via + final, through=True, preview=bool(preview))
    names, through = _places(s, saved)
    if count:
        expected = int(count[1].translate(zh.COUNT_DIGITS))
        if len(names) != expected:
            raise ValueError(zh.WRONG_COUNT.format(expected, len(names)))
    if through and len(names) < 2:
        raise ValueError(zh.MISSING_END)
    return Intent("route", names, (through or bool(nonstop)) and len(names) > 1, bool(preview))
