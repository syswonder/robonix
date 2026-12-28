# SPDX-License-Identifier: Apache-2.0
"""Mandarin progress messages for saved landmark navigation."""

DISTANCE_UNAVAILABLE = "导航失败。Nav2 反馈的剩余路径长度为 0 米，仅凭该反馈无法确定机器人距目标多远。"

RECEIVED = "已收到语义目标，等待地图生命周期校验"
UNINITIALIZED = "语义地标未初始化"
CHECKING_MAP = "正在校验 map_id、generation、localization mode 和保存的 Pose"
MATCHED = "已匹配保存的地图 Pose；map={} generation={}"
STARTED = "Robonix navigation run {} 已开始"

UTTERANCE_SEPARATORS = r"[\s\u3000,，。.!！?？、;；:：'\"“”‘’()（）\[\]【】<>《》_-]+"
