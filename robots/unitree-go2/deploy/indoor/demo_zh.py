# SPDX-License-Identifier: MulanPSL-2.0
"""Mandarin room names, Client prompts and expected speech responses."""

ENTRANCE = "入口"
CORNER = "转角"
ROOM = "房间"
LOBBY = "大厅"
ELEVATOR = "电梯"
START = "起点"
FIRST = "目标点一"
READY = "仿真已就绪。试试「有哪些地点」「经过入口和转角，最后到房间」。Ctrl+C 结束。"
DEPARTURE = "正在前往"
LIST_PLACES = "有哪些地点"

# The expected text is independent of the Pilot's response templates.
UNKNOWN = ("去入口然后去未知地点", "没认出")
PREVIEW = ("预览经过入口和转角，最后到房间", "仅预览")
CANCEL = ("依次去入口、转角和房间", "已取消导航")
SINGLE = ("去目标点一", "已到达终点目标点一")
STATIONS = ("依次去大厅、电梯和房间", "已依次到达大厅、电梯、房间")
THROUGH = ("经过电梯和入口，最后回到起点", "已到达终点起点")
