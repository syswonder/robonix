# SPDX-License-Identifier: Apache-2.0
"""Mandarin descriptions and Client responses for the named sport actions."""

STATUS = "查询{}任务状态；受理不代表物理完成。"
CANCEL = "取消宇树 Go2 当前动作；run_id 为空时取消当前共享运行，操作者仍需确认停止。"

REJECTED = "动作 Skill 未接受请求，机器狗未因本次指令开始动作；请检查运行状态。"
ACCEPTED = "动作 Skill 已受理请求；SDK 回执不代表实机动作完成，请观察机器狗。"
UNCONFIRMED = "未能确认动作 Skill 是否受理；请检查状态，勿当作实机动作成功。"
STOPPING = "正在通过 Robonix Skill 请求停止当前动作，请确认机器狗已经停止。"
REQUESTED = "已识别动作指令，正交给 Go2 动作 Skill；请观察实际执行情况。"
UNKNOWN = "未识别到单一明确的 Go2 动作指令，未下发动作。"
