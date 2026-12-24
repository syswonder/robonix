---
description: 展厅导览技能 — 用于"带我参观一下吧 / 带我们参观 / 导览"等整馆讲解请求; 这类请求走本技能, 不要路由到 scene goal_near / goal_room.
---

# tour_guide — 导览

先调 `list_areas()` 取导览路线. 每一站: 先关跟随, 再导航到该区域坐标; 到达后开跟随, 再调 `introduce(area=<区域名>)` 返回 `narration`, 用扬声器原样播报. 导航与跟随都操控底盘、互斥, 必须一关一开.

## 何时使用（意图路由）

- 用户说"带我参观一下吧 / 带我们参观 / 导览一下"等整馆讲解请求, 走本技能 `tour_guide` (先 `list_areas()` 再逐站 `introduce()` 讲解).
- 不要把这类整馆讲解请求路由到 `scene goal_near` / `goal_room`: scene 是带人去某个**已注册对象/房间**的语义导航, 不负责讲解词. 只有"去某个具体地点/房间"才走 scene.

## 区域清单

清单(顺序、area 名、坐标、讲解词)不在这里维护, 源数据是部署 manifest `robonix_manifest.yaml` 中本技能的 `config.areas`; 运行时用 `list_areas()` 读取. 列表顺序就是导览顺序.

每个站点是一个整体 `{area, coordinate, narration}`: `coordinate` 是 `[x, y, yaw]`, `narration` 就是 `introduce()` 会返回的文案. 配置里校验不通过的站点会被整组丢弃, 所以 `list_areas()` 返回的就是可用的完整路线.

## 工具

- `list_areas()` — 返回导览路线: `areas` 按导览顺序, 每一项是 `{area, coordinate}`; 讲解词不在这里返回, 由 `introduce()` 提供. 出发前调一次即可, 不必每站都调.
- `introduce(area=<区域名>)` — 返回该区域的 `narration`, 原样播报, 不改写、不合并.
- `kb_search(query=<问题>)` — 本地知识库查询(北大信研院官网知识库), 返回 `confidence`(0~1 置信度) + `content`(检索到的原文片段), 见下.
- `search(query=<关键词>)` — 联网搜索, 见下.

## 本地知识库查询


游客问到讲解词以外的问题(机构、技术、人物、活动等)时, **优先**调 `kb_search(query=<问题>)`, 用完整问句效果好(例:「研究院的首席科学家有哪些」).

- `confidence >= 0.45`: 本地知识库命中较好, 直接根据 `content` 用自己的话组织一两句口语化答案, 不用照念原文.
- `confidence < 0.45`: 本地知识库覆盖不足, 不要硬答; 先可换关键词再查一次, 仍低则改用 `search(query=<关键词>)` 联网搜索.

## 联网搜索

本地知识库低置信度或查不到, 或游客问到知识库以外/时效性很强的问题时, 调 `search(query=<关键词>)` 联网查资料, 再用自己的话组织成一两句答案, 然后调 `speak(target="", text=<答案>)` (即 `robonix/service/speech/speak`, target 留空用默认扬声器) 从扬声器播报; 导览流程本身不依赖搜索.

- 不要输出大段分析、推理过程或搜索结果原文, 不要照着格式念.
- 回答用口语化的讲解语气, 像面对面和游客聊天, 一两句话即可.
- 搜索结果必须经过 `speak` 从扬声器输出; 不要只在文字里回答. `speak` 不可用时退回文字回答并说明.

## 跟随开关

导航和跟随(go2_robottrack)都要操控底盘, 两者互斥, 必须错开:
- 关跟随: 调 `robonix/primitive/follow/enable(operation="disable")` — 停止图像采集/模型转发/cmd_vel 发布, 底盘零速停车.
- 开跟随: 调 `robonix/primitive/follow/enable(operation="enable")` — 恢复跟随管线.
两者都幂等, 可重复调用; 关/开时机见下「流程」.

## 流程

一次一个区域, 走到并讲完再下一个:

1. 关跟随: 调 `robonix/primitive/follow/enable(operation="disable")`.
2. 按 `list_areas()` 返回的路线导航到该区域的坐标, 等到达后再继续.
3. 开跟随: 调 `robonix/primitive/follow/enable(operation="enable")`.
4. 调 `introduce(area=<区域名>)`, 把返回的 `narration` 原样念给用户, 不改写、不合并.
5. 念完通知 pilot 问用户: 还有其他问题, 还是前往别的区域.
6. 用户提问 → 答完回 5; 换区域 → 回 1; 结束 → 收尾.

## 约束

- **一次只处理一个区域**, 不要在一个回合里连发多个调用.
- 顺序默认按 manifest 中 `config.areas` 的列表顺序; 用户指定区域就听用户的, 未到的区域记下来, 不重复、不遗漏.
- 各工具都没有持久化状态, 也没有游标: 未到的区域清单由**你自己**维护.
