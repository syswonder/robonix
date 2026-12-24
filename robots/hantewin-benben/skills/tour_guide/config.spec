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

  # ── Optional config for the search() tool; all have defaults, so it works unconfigured ──
  #
  # backend      string, "baidu" (default) or "bing". Baidu has better Chinese relevance;
  #              the Baidu backend uses the mobile search page to avoid desktop security verification for server IPs.
  # max_results  int, 1-20, default 5. Number of results returned per search.
  # timeout_s    number, > 0, default 10. HTTP timeout per search (seconds).
  backend: baidu
  max_results: 5
  timeout_s: 10

  # ── Optional config for kb_search() local knowledge base retrieval; all have defaults, so it works unconfigured ──
  #
  # Knowledge base chunks are packaged with the skill in tour_guide_skill/data/chunks.jsonl; no configuration is needed by default.
  #
  # kb_chunks_path           string. Chunks JSONL path; relative paths are resolved against the package root.
  #                          Default tour_guide_skill/data/chunks.jsonl.
  # kb_top_k                 int, 1-10, default 5. Number of original chunks returned to the model.
  # kb_confidence_threshold  number, 0-1, default 0.45. Below this value, local knowledge base coverage is
  #                          considered insufficient, and the model should use search() for web search.
  kb_top_k: 5
  kb_confidence_threshold: 0.45
