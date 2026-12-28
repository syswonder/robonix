# SPDX-License-Identifier: Apache-2.0
"""Original labels and operator notes from one 2026 Go2 EDU session."""

# The SDK call, arguments and action availability live in catalog.py.
LABELS = {
    "hello": ("打招呼", "2026-09-27 本机 Client 语音实测动作明显"),
    "stretch": ("伸展", "2026-09-27 本机 Client 语音实测动作明显"),
    "dance_1": ("舞蹈一", "2026-09-27 本机 Client 语音实测完整跳完、站姿正常"),
    "dance_2": ("舞蹈二", "2026-09-27 本机 Client 语音实测自然收尾、站姿正常"),
    "new_year_greeting": ("拜年", "2026-09-27 本机 Client 语音实测与遥控器拜年一致，结束后正常静止"),
    "crouch": ("卧倒再起身", "2026-09-27 本机 Client 语音实测先卧倒、再自行站起并静止"),
    "handstand": ("倒立展示", "2026-09-27 本机 Client 语音实测进入倒立并完整退出"),
    "handstand_walk": ("倒立行走", "2026-09-27 本机 Client 语音分别实测 0.06 m/s × 2 s 和 5 s 前进，并自行恢复"),
}

HELLO_STRETCH = "2026-09-27 本机 Go2 EDU 的 Client 语音触发，操作者确认动作明显；日志有 StopMove 响应，不代表其他固件支持"
DANCE_1_DANCE_2 = "2026-09-27 本机 Go2 EDU 的 Client 语音分别触发 Dance1/Dance2，操作者确认完整/自然收尾且站姿正常；仅适用于这两项"

MANUAL_SUPPORT = {
    "hello": HELLO_STRETCH,
    "stretch": HELLO_STRETCH,
    "dance_1": DANCE_1_DANCE_2,
    "dance_2": DANCE_1_DANCE_2,
    "new_year_greeting": "2026-09-27 本机 Go2 EDU 的 Client 语音触发，操作者确认与遥控器拜年一致，结束后正常静止；不代表其他固件支持",
    "crouch": "2026-09-27 本机 Go2 EDU 的 Client 语音触发，操作者确认先卧倒再站起，结束后静止；不代表其他固件支持",
    "handstand": "2026-09-27 本机 Go2 EDU 的 Client 语音触发，操作者确认完整进入及退出倒立；不代表其他固件支持",
    "handstand_walk": "2026-09-27 本机 Go2 EDU 的 Client 语音分别触发 0.06 m/s × 2 s 和 5 s 倒立前进；操作者确认 5 s 版明显更远、自行恢复正常站姿且完全静止",
}
