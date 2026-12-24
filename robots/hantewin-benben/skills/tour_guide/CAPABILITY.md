---
description: Exhibition hall tour guide skill — for whole-venue narration requests such as "show me around / give us a tour / tour guide"; route these requests to this skill, not to scene goal_near / goal_room.
---

# tour_guide — Tour guide

First call `list_areas()` to get the tour route. For each stop: disable follow first, then navigate to that area's coordinate; after arriving, enable follow, then call `introduce(area=<area name>)` to get `narration` and play it verbatim through the speaker. Navigation and follow both control the chassis and are mutually exclusive, so one must be disabled before the other is enabled.

## When to use (intent routing)

- When the user asks for a whole-venue narration request such as "show me around / give us a tour / give a tour guide", use this skill `tour_guide` (first `list_areas()`, then `introduce()` stop by stop for narration).
- Do not route such whole-venue narration requests to `scene goal_near` / `goal_room`: scene is semantic navigation that takes a person to a **registered object/room** and does not handle narration. Only "go to a specific place/room" should use scene.

## Area list

The list (order, area names, coordinates, narration) is not maintained here; the source data is this skill's `config.areas` in the deployment manifest `robonix_manifest.yaml`, read at runtime via `list_areas()`. The list order is the tour order.

Each stop is a whole `{area, coordinate, narration}` group: `coordinate` is `[x, y, yaw]`, and `narration` is the text `introduce()` returns. Stops that fail validation in the config are dropped as a whole group, so what `list_areas()` returns is the complete usable route.

## Tools

- `list_areas()` — returns the tour route: `areas` in tour order, each item `{area, coordinate}`; narration is not returned here, but provided by `introduce()`. Call once before departure; no need to call at every stop.
- `introduce(area=<area name>)` — returns the `narration` for that area, played verbatim without rewriting or merging.
- `kb_search(query=<question>)` — local knowledge base query (Zhejiang Peking University Information Technology Institute official website knowledge base), returning `confidence` (confidence 0~1) + `content` (retrieved original snippets), see below.
- `search(query=<keywords>)` — web search, see below.

## Local knowledge base query

When a visitor asks questions beyond the narration (institutions, technology, people, events, etc.), **prefer** calling `kb_search(query=<question>)`; full questions work best (e.g. "What are the institute's chief scientists?").

- `confidence >= 0.45`: good local knowledge base hit; answer directly from `content` in one or two conversational sentences in your own words, without reading the original text aloud.
- `confidence < 0.45`: insufficient local knowledge base coverage; do not force an answer; first try different keywords and query again, and if still low switch to `search(query=<keywords>)` for web search.

## Web search

When the local knowledge base has low confidence or no results, or when a visitor asks about topics outside the knowledge base / strongly time-sensitive questions, call `search(query=<keywords>)` to look up material online, then organize it in your own words into a one- or two-sentence answer, and call `speak(target="", text=<answer>)` (i.e. `robonix/service/speech/speak`; leave target empty to use the default speaker) to play it through the speaker. The tour flow itself does not depend on search.

- Do not output long analysis, reasoning, or raw search results, and do not read the formatted output aloud.
- Answer in a conversational tour-guide tone, like chatting face to face with a visitor, in one or two sentences.
- Search results must be output through `speak` via the speaker; do not answer only in text. If `speak` is unavailable, fall back to a text answer and explain.

## Follow switch

Navigation and follow (go2_robottrack) both control the chassis and are mutually exclusive, so they must be staggered:

- Disable follow: call `robonix/primitive/follow/enable(operation="disable")` — stop image capture/model forwarding/cmd_vel publishing, and stop the chassis at zero speed.
- Enable follow: call `robonix/primitive/follow/enable(operation="enable")` — resume the follow pipeline. Both are idempotent and can be called repeatedly; see "Flow" below for when to disable/enable.

## Flow

One area at a time: walk to it and finish narrating before moving to the next:

1. Disable follow: call `robonix/primitive/follow/enable(operation="disable")`.
2. Navigate to that area's coordinate along the route returned by `list_areas()`, and wait until arrival before continuing.
3. Enable follow: call `robonix/primitive/follow/enable(operation="enable")`.
4. Call `introduce(area=<area name>)` and read the returned `narration` verbatim to the user, without rewriting or merging.
5. After narrating, notify pilot to ask the user: any other questions, or go to another area.
6. User asks a question → answer then back to 5; change area → back to 1; finish → wrap up.

## Constraints

- **Handle only one area at a time**; do not issue multiple calls in a single turn.
- Order defaults to the list order of `config.areas` in the manifest; if the user specifies an area, follow the user's choice, record areas not yet visited, and do not repeat or omit.
- No tool has persistent state or a cursor: you maintain the list of unvisited areas **yourself**.
