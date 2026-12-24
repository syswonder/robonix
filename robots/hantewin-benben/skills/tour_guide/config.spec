# Runtime config accepted by the tour_guide skill.
#
# This file documents the mapping passed as this package's `config:` value in
# robonix_manifest.yaml. It is documentation, not a runtime schema: the package
# itself validates what it reads (see `_validate_areas` in
# tour_guide_skill/main.py).

config:
  # list. The tour script, in the order the guide walks it. The live copy for
  # a deployment lives in robonix_manifest.yaml — there is no default here and
  # the package has no fallback, so a venue that provides no valid entry fails
  # CMD_INIT instead of narrating a placeholder venue.
  #
  # Each entry is ONE stop, stored as a whole {area, coordinate, narration}
  # group so the pieces can never drift into parallel arrays that don't line
  # up. Validation is per group: an entry that fails any check below is
  # dropped in full (logged as a warning), and the rest of the route stays
  # usable. Only when every entry is dropped does CMD_INIT fail.
  #
  #   area         string, required, non-blank, unique within the list.
  #                Doubles as the `area` argument to introduce(). Names,
  #                order and coordinates live only here — CAPABILITY.md just
  #                points at this list, and list_areas() serves it.
  #
  #   coordinate   [x, y, yaw] numbers, required. x/y in metres, yaw in
  #                radians (the model navigates with it, aiming for yaw
  #                precision 0.05). introduce() itself only returns the
  #                narration; the coordinate is what a walk to this stop uses.
  #
  #   narration    string, required, non-blank. Returned verbatim by
  #                introduce(); the caller plays it as-is, so write it the
  #                way it should be heard, not as notes about the area.
  areas: []

  # ── search() 工具的可选配置, 全部有默认值, 不配也能工作 ──
  #
  # backend      string, "baidu" (默认) 或 "bing". 百度中文相关性更好;
  #              百度后端走移动端搜索页, 避免桌面端对服务器 IP 的安全验证.
  # max_results  int, 1-20, 默认 5. 每次搜索返回的结果条数.
  # timeout_s    number, > 0, 默认 10. 单次搜索的 HTTP 超时(秒).
  backend: baidu
  max_results: 5
  timeout_s: 10

  # ── kb_search() 本地知识库检索的可选配置, 全部有默认值, 不配也能工作 ──
  #
  # 知识库分块随技能打包在 tour_guide_skill/data/chunks.jsonl, 默认无需配置.
  #
  # kb_chunks_path           string. 分块 JSONL 路径; 相对路径按包根目录解析.
  #                          默认 tour_guide_skill/data/chunks.jsonl.
  # kb_top_k                 int, 1-10, 默认 5. 返回给模型的原文分块条数.
  # kb_confidence_threshold  number, 0-1, 默认 0.45. 低于该值视为本地知识库
  #                          覆盖不足, 模型应改用 search() 联网搜索.
  kb_top_k: 5
  kb_confidence_threshold: 0.45
