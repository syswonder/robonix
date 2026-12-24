"""工位配置（``workcell.yaml``）的解析器：只管格式与类型，不管语义。

这份文件住在**部署仓库根**的 ``config/workcell.yaml``（``rbnx boot`` 所在目录），
部署仓库根还有一份模板 ``config/workcell.example.yaml``。理由和 Robonix 手册
§3.4 一致：地址与工位边界都是**这台机器**的属性，不属于可复用的
软件包。

为什么不 `import yaml`
-----------------------
交付件保持零第三方运行时依赖：现场机器上只有 python3，多一个依赖就多一个
装不上的可能。所以这里只认一个**极小的 YAML 子集**：两级、小节 + 缩进的键值。

    tcp:                    # 顶格：小节名，后面不能直接跟值
      host: 192.168.0.104   # 缩进一层：键: 值
      port: 2000
      allowed_hosts: [192.168.0.104]   # 行内列表，方括号里逗号分隔

    workspace:
      z: [-200.0, 1270.0]


文件本身就是**合法 YAML** —— 外部工具链可以照常 `yaml.safe_load` 同一份文件，
只是我们不依赖它。反过来，`yaml.safe_load` 能读的东西这里读不了（多级嵌套、
行内 `{}`、锚点……），遇到就报错，**不猜**。

小节与键的白名单在 `SECTIONS` 里。拼错一个键（`prot` 写成 `port`）必须炸：
「我以为配上了，其实那行被忽略」是最坏的一种静默失败 —— 地址配错会连到
另一台机器，限位配错会让越界目标发下去。

语法/类型错误一律带**行号**；缺必填小节或键的报错可能没有行号。
`SettingsError` 继承 ValueError，调用方只处理一种异常。
"""

from __future__ import annotations

import math
import os

# 轴的顺序 = MCS 数组的顺序 = get_state(MCS) 的 position[0..5]。不要重排。
AXES = ("x", "y", "z", "rx", "ry", "rz")

# 小节 -> {键: 值类型}。新增配置项就加在这里，别在业务代码里自己读文件。
SECTIONS = {
    # PLC 的默认目标 + 白名单。请求里给了 target_host / target_port 就以请求为准。
    "tcp": {"host": "host", "port": "port", "allowed_hosts": "hosts"},
    # 工作空间（笛卡尔限位框，基座系）。每个轴一行 `轴: [最小, 最大]`，null = 不限。
    "workspace": dict(
        {"enabled": "bool"},
        **{name: "range" for name in AXES},
    ),
}

# 小节里必须有值的键（其余可选）。缺了就是配置错，不给默认值 ——
# 补一个默认地址等于「悄悄连到某台机器上」，补一个默认限位等于「悄悄放宽边界」。
REQUIRED = {
    # allowed_hosts 必填：空着不写等于「不限制」，而 AA55 没有会话隔离，
    # 网段里任何认这个帧的设备都会被驱动。必须由人显式写出来（[] 或 null = 不限）。
    "tcp": ("host", "port", "allowed_hosts"),
    "workspace": (),
}

_NULLS = ("null", "none", "~", "-")
_TRUES = ("true", "yes", "on")
_FALSES = ("false", "no", "off")


class SettingsError(ValueError):
    """配置文件读不懂。消息里带行号与原始内容，直接能贴给现场。"""


# ── 值的类型 ────────────────────────────────────────────────────────────────
def _bool(raw: str, lineno: int, key: str) -> bool:
    low = raw.strip().lower()
    if low in _TRUES:
        return True
    if low in _FALSES:
        return False
    raise SettingsError(
        "第 %d 行：%s 只能是 true / false，收到 %r" % (lineno, key, raw.strip())
    )


def _items(raw: str, lineno: int, key: str) -> list:
    """把 `[a, b, c]` 或裸值拆成条目（已去引号、去空）。"""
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
            "第 %d 行：%s%s 必须是数字，收到 %r" % (lineno, key, where, text)
        ) from None
    if not math.isfinite(val):
        raise SettingsError(
            "第 %d 行：%s%s 必须是有限值，收到 %r" % (lineno, key, where, text)
        )
    return val


def _range(raw: str, lineno: int, key: str) -> tuple:
    body = raw.strip()
    if body.lower() in _NULLS:
        return None
    if not (body.startswith("[") and body.endswith("]")):
        raise SettingsError(
            "第 %d 行：%s 要写成 [最小, 最大] 或 null，收到 %r" % (lineno, key, raw)
        )
    parts = body[1:-1].split(",")
    if len(parts) != 2:
        raise SettingsError(
            "第 %d 行：%s 的区间必须有且只有两个数，收到 %d 个（%r）"
            % (lineno, key, len(parts), raw)
        )
    lo, hi = (_float(p, lineno, key) for p in parts)
    if lo > hi:
        raise SettingsError(
            "第 %d 行：%s 的最小值 %.3f 大于最大值 %.3f —— 写反了？"
            % (lineno, key, lo, hi)
        )
    return (lo, hi)


def _host(raw: str, lineno: int, key: str) -> str:
    text = raw.strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in "\"'":
        text = text[1:-1].strip()
    if not text:
        raise SettingsError("第 %d 行：%s 不能为空" % (lineno, key))
    if any(ch.isspace() for ch in text):
        # 带空格的地址一定是引号没配对，而不是一台真的主机。
        raise SettingsError("第 %d 行：%s 里不能有空格（%r）" % (lineno, key, raw.strip()))
    return text


def _port(raw: str, lineno: int, key: str) -> int:
    text = raw.strip()
    try:
        val = int(text, 10)
    except ValueError:
        raise SettingsError("第 %d 行：%s 必须是整数端口，收到 %r" % (lineno, key, raw.strip())) from None
    if not 0 < val < 65536:
        raise SettingsError("第 %d 行：%s 必须在 1..65535 之间，收到 %d" % (lineno, key, val))
    return val


def _hosts(raw: str, lineno: int, key: str) -> tuple:
    """白名单：`[a, b]` 行内列表，也接受单个地址（不带方括号）。

    **只做精确匹配**，不解析网段——`192.168.0.0/24` 写进来会在这里被拒，
    而不是在运行期变成「整段都连不上」。
    """
    body = raw.strip()
    if body.lower() in _NULLS:
        # 显式关闭。危险，但比「漏写一行、悄悄不限」好：这条是写出来的。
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
                "第 %d 行：%s 的列表里不能出现 null（整项不限制请把整个值写成 null）"
                % (lineno, key)
            )
        if any(ch.isspace() for ch in text):
            raise SettingsError(
                "第 %d 行：%s 里的 %r 带空格 —— 多个地址用逗号分隔，别用空格"
                % (lineno, key, text)
            )
        if "/" in text:
            raise SettingsError(
                "第 %d 行：%s 不支持网段（%r）；白名单是精确匹配，请逐个写出地址"
                % (lineno, key, text)
            )
        if text not in items:          # 重复不算错，去重即可
            items.append(text)
    return tuple(items)


_COERCE = {
    "bool": _bool,
    "range": _range,
    "host": _host,
    "port": _port,
    "hosts": _hosts,
}


# ── 解析 ────────────────────────────────────────────────────────────────────
def _top_level(body: str, lineno: int, seen: dict):
    """处理顶格的 `小节:`。只认小节名，后面不能跟值。"""
    if ":" not in body:
        raise SettingsError(
            "第 %d 行：顶格的行只能是小节名，例如 `tcp:`（收到 %r）" % (lineno, body)
        )
    name, rest = body.split(":", 1)
    name = name.strip().lower()
    if name in seen:
        raise SettingsError("第 %d 行：小节 %s 重复定义" % (lineno, name))
    if name not in SECTIONS:
        # 常见错误：把键顶格写了（旧版限位文件就是那个形状）。
        for section, spec in SECTIONS.items():
            if name in spec:
                raise SettingsError(
                    "第 %d 行：%s 是 %s 小节里的键，要缩进到 `%s:` 下面"
                    % (lineno, name, section, section)
                )
        raise SettingsError(
            "第 %d 行：不认识的小节 %r（只允许 %s）"
            % (lineno, name, "、".join(SECTIONS))
        )
    if rest.strip():
        raise SettingsError(
            "第 %d 行：%s 是小节名，后面不能直接跟值（%r）；把值缩进到下一行"
            % (lineno, name, rest.strip())
        )
    return name


def parse(text: str) -> dict:
    """把文件内容解析成 `{小节: {键: 值}}`。

    值已按类型转换：`bool` → bool、`range` → (min, max) 或 None、
    `host` → str、`port` → int、`hosts` → tuple。缺的键不补
    （`workspace.enabled` 除外，它默认 true）；`REQUIRED` 里列的键缺了直接报错。
    """
    out: dict = {}
    if text.startswith("﻿"):     # Windows 记事本会加 BOM
        text = text[1:]
    current = None                    # 当前小节名
    lacks_section = True              # 还没遇到过任何小节

    for lineno, line in enumerate(text.splitlines(), 1):
        # 值里不会出现 '#'（地址、数字、true/false/null 都不含它），
        # 所以先截注释是安全的。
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
                "第 %d 行：缩进的行必须属于某个小节（先在顶格写 `tcp:` 之类）" % lineno
            )
        if ":" not in body:
            raise SettingsError(
                "第 %d 行：不是 `键: 值` 的形状（%r）" % (lineno, line.strip())
            )
        key, raw = body.split(":", 1)
        key = key.strip().lower()
        spec = SECTIONS[current]
        if key not in spec:
            raise SettingsError(
                "第 %d 行：%s 小节里不认识的键 %r（只允许 %s）"
                % (lineno, current, key, ", ".join(spec))
            )
        if key in out[current]:
            raise SettingsError("第 %d 行：%s.%s 重复定义" % (lineno, current, key))
        if not raw.strip():
            raise SettingsError("第 %d 行：%s.%s 缺值" % (lineno, current, key))
        out[current][key] = _COERCE[spec[key]](raw, lineno, key)

    for name, block in out.items():
        for key in REQUIRED.get(name, ()):
            if key not in block:
                raise SettingsError("%s 小节缺 %s（这一项没有默认值）" % (name, key))
    if "workspace" in out:
        out["workspace"].setdefault("enabled", True)
    return out


def load(path: str) -> dict:
    """读文件并解析。IO 错误也收成 `SettingsError`，调用方只处理一种异常。"""
    try:
        with open(path, "r", encoding="utf-8") as fh:
            text = fh.read()
    except OSError as exc:
        raise SettingsError("读不了配置文件 %s：%s" % (path, exc)) from None
    return parse(text)


def section(data: dict, name: str, source: str = "<inline>") -> dict:
    """取一个小节；缺席就报错。

    **不给空字典兜底**：把「没写」当成「没配」会让缺项一路走到运行期，
    变成「地址为空」「限位为 None」这种更难查的故障。
    """
    try:
        return data[name]
    except KeyError:
        raise SettingsError("%s：缺少 %s 小节" % (source, name)) from None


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
        "%s 必须是布尔值（true/false/yes/no/on/off/1/0），收到 %r" % (name, value)
    )


# ── 组合出来的东西 ──────────────────────────────────────────────────────────
class TcpTarget:
    """PLC 的默认目标 + 白名单。

    请求里给了目标就以请求为准，这里是「不填会打到哪」；白名单是
    「可以被驱动的是谁」。两者放在一起，因为它们必须同时正确才有意义。
    `allowed_hosts` 为空元组 = 显式不限。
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
    """从解析结果里取 tcp 目标。缺小节 / 缺键都是配置错误。"""
    block = section(data, "tcp", source)
    for key in REQUIRED["tcp"]:
        if key not in block:
            raise SettingsError("%s：tcp 小节缺 %s" % (source, key))
    return TcpTarget(block["host"], block["port"], block["allowed_hosts"])


def merged_allowed_hosts(tcp: TcpTarget) -> list:
    """白名单 = 配置里写的那些 + 默认目标本身。

    默认目标必须并进来，否则「不填 target_host」这条最常用的路径会被自己的
    白名单挡成 te=6，而且报错信息看起来像配置没问题。
    白名单为空（`null` / `[]`）= 显式不限制，保持为空、不偷偷塞东西。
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


# ── 指定配置文件路径 ────────────────────────────────────────────────────────
# 部署仓库根的标志文件形态：``robonix_manifest*.yaml``（含 .local.yaml）。
# ``rbnx boot`` 只会在这种目录里运行，所以拿它当
# 「这里才是部署根」的判据，比写死 ``packages/primitives/<name>`` 的层级稳。
DEPLOY_MARKERS = ("robonix_manifest*.yaml",)


def find_deploy_root(start: str, max_up: int = 8):
    """从 ``start`` 逐级向上找部署仓库根；找不到返回 ``None``。

    为什么需要向上找
    ----------------
    ``rbnx boot`` 把 ``url:`` 型包克隆到 ``<部署根>/rbnx-boot/cache/<repo>/``，
    本地 ``path:`` 检出通常也位于部署根下；``workcell.yaml`` 住在部署仓库根。
    按「有没有 ``robonix_manifest*.yaml``」向上查找，两种布局都能找到同一份文件；
    即使部署根之外的单包检出，也会继续尝试环境变量、当前目录与包根候选。

    ``max_up`` 给 8 只是宽松的上限，避免异常目录结构下无限向上查找。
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
        if parent == path:          # 到根了
            break
        path = parent
    return None


def config_candidates(raw: str, pkg_root: str) -> list:
    """``workcell_file`` 的解析顺序。

    1. 绝对路径 → 直接用；
    2. 部署仓库根（从包根向上找 ``robonix_manifest*.yaml``）；
    3. ``RBNX_INVOCATION_CWD``（当前 rbnx 设为部署清单目录；旧版本可能为包目录）；
    4. 当前工作目录；
    5. 包根 —— 只用于本包自己的单测 / 离线开发。

    部署根排第一是为了让同一份包在**不同工位**复用：换工位只改部署仓库里的
    ``config/workcell.yaml``，不改包源码树。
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
    # 去重但保序（同一条路径出现两次只会让报错信息更长）。
    out = []
    for path in cands:
        if path not in out:
            out.append(path)
    return out
