# SPDX-License-Identifier: Apache-2.0
"""Mandarin phrases for the Go2 sport action router."""

NEGATIONS = ("不要", "别", "不许", "停止", "取消", "不想", "不能", "别再")
STOP_UTTERANCES = frozenset({"停下", "停下来", "停止动作", "停止表演",
                             "结束表演", "取消当前动作", "停止跳舞", "停止舞蹈"})
PUNCTUATION = r"[\s，。！？,.!?]+"
QUESTIONS = ("吗", "么")
EXCLUDED = ("鞠躬", "鞠个躬", "左右摆动", "摇摆", "前跳", "向前跳", "后空翻")
HANDSTAND = "倒立"
WALK = ("走", "前进", "移动")
ACTIONS = {
    "new_year_greeting": ("拜年", "拜个年"),
    "crouch": ("蹲下再起来", "卧下再起身", "卧倒再起身", "卧倒再起来"),
    "dance": ("舞蹈", "跳舞", "支舞", "个舞"),
    "stretch": ("伸展", "拉伸"),
    "hello": ("打招呼", "打个招呼", "挥手"),
}
