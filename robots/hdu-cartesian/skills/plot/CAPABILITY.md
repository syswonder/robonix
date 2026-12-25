---
description: Plotting skill — write Chinese/English text, plot declarative JSON scenes directly, generate images from prompts, render debug PNG previews, trace images into pen strokes, and list drawable files.
---

# plot skill

Turns text, declarative scenes, and raster images into waypoints and executes them through the hdu_cass_plc primitive. It never executes model-written Python and never touches the PLC directly.

## MCP tools

### `write` (`robonix/skill/plot/write`)

Write Chinese/English text on the paper.

- `text` (string, required): ASCII `A-Z a-z 0-9`, space, newline, and the 3755 GB2312 level-1 hanzi in the vendored single-stroke font.
- **Punctuation is not supported** (fullwidth CJK punctuation such as fullwidth commas, periods, question/exclamation marks, colons, semicolons, and enumeration commas, plus ASCII punctuation); such characters return `success=false` rather than being skipped. Strip or replace them before calling.
- Layout arguments (millimetres):
  - `font_size_mm` — cap height; default 10.0 mm, minimum 2.0 mm.
  - `line_spacing` — multiplier of `font_size_mm`; default 1.5.
  - `letter_spacing_mm` — extra gap per glyph; default 0.5 mm.
  - `origin_x` — left edge of the text block; default 5.0 mm.
  - `origin_y` — baseline of the first line, or `0`/negative to use the configured default; a negative configured value selects the top-aligned default (block top-aligned at the workspace top).
  - `workspace` — override only the drawable x/y rectangle; all-zero or invalid x/y bounds fall back to the configured workspace; pen heights (`z_up`/ `z_down`) always come from `config/plotter.yaml`.
- `dry_run=true` returns the waypoint count and bounding box without moving.
- `auto_home=true` runs the primitive home routine after a successful write.

Numeric fields use `0` as "use the configured default" (and `origin_y <= 0` selects the configured default).

### `config` (`robonix/skill/plot/config`)

Read-only policy flags for the planner. Call it before choosing a drawing path; it never moves the machine and writes no files.

- `debug`: `render_preview` is enabled, and every non-dry-run `scene` writes `output_dir/last_preview.png` before moving.
- `imagegen_ready`: `prompt` is enabled and has a base URL and model. `imagegen_enabled=true` alone is not enough.
- `home_before_draw`: draw tools run the primitive HOME routine before the move sequence.
- `preview_name` is fixed to `last_preview.png`.

Planning rules: structured/geometric requests use `home → render_preview (debug only) → scene`; free-form requests with `imagegen_ready=true` use `home → prompt`, falling back to `scene` on failure. Pass `skip_home=true` / `skip_preview=true` when a step was already performed so the skill does not repeat it. Text requests use `write` directly.

### `scene` (`robonix/skill/plot/scene`)

Primary tool for drawing a declarative scene. Convert the JSON scene straight into pen-down polylines and plot it.

- `spec` (string, required): JSON object with `strokes` and/or `shapes`; optional `width_mm` and `height_mm` default to the effective workspace size. Supported shapes: `line`, `polyline`, `polygon`, `rect`, `circle`, `ellipse`, `arc`. Coordinates are millimetres relative to the canvas, origin at the lower-left, +Y up.
- The scene is not rasterised and no ink outline is traced: every stroke is drawn exactly once (not as two parallel outline sides). Shapes are sampled polylines: circles use 128 points and arcs roughly 5-degree steps (up to 256 segments). Strokes and `polyline`/`path` accept `closed`; `polygon`/`rect`/`circle`/`ellipse` are inherently closed and `line`/`arc` are open. `width_mm` is ignored for plotting because the pen tip defines line width.
- `offset_x` / `offset_y` translate the canvas origin inside the workspace.
- `dry_run=true` returns the stroke/waypoint counts and bounding box without moving; `auto_home=true` homes after a successful draw.
- The primitive HOME routine runs before the move sequence unless `skip_home=true`; after a successful draw `auto_home` homes again.
- With `debug=true`, the same scene is rendered to `output_dir/last_preview.png` before moving unless `skip_preview=true`. Preview failures are warnings and never block drawing. `dry_run=true` never homes and never writes a preview.
- `workspace` can override the configured x/y rectangle per call; pen heights always come from `config/plotter.yaml`.

### `prompt` (`robonix/skill/plot/prompt`)

Generate an image from a text prompt and draw it. This is the preferred path for free-form/illustrative requests when `config` reports `imagegen_ready=true`; use `scene` when the request specifies exact geometry, coordinates, or JSON.

- The skill calls the OpenAI-compatible image service configured by `imagegen_base_url` / `imagegen_model`, writes the returned PNG into `output_dir` (every successful generation is written before tracing), then traces it with the image pipeline.
- Disabled by default. Requires the skill config `imagegen_enabled: true` plus a non-empty base URL and model. When disabled or misconfigured it returns `success=false` without a network request.
- `trace` defaults to `lineart`; `skeleton` and `outline` can be requested explicitly.
- Generated PNGs are tagged only with `robonix_orientation=screen` (no stored millimetre scale/offset metadata), so the tool draws them upright by default; a later `image` call with `scale=0` auto-fits them to the paper. Pass `flip=true` to draw the raw raster direction (vertically mirrored).
- `dry_run=true` still generates the PNG and plans waypoints but does not move the machine. `output_name` is sanitised to one `.png` file inside `output_dir`; `overwrite=true` replaces an existing file.
- On failure, fall back to `scene` with a simple declarative scene authored from the request instead of retrying the same prompt.
- The primitive HOME routine runs before the move sequence unless `skip_home=true`; `auto_home` homes after a successful draw.
- This is a separate text-to-image service, not the robot's VLM. The VLM can understand images but cannot generate them.

### `render_preview` (`robonix/skill/plot/render_preview`)

Render the same declarative JSON scene to a black-on-white line-art PNG.

- This is a debug/preview tool, enabled only when the skill config has `debug: true`. With `debug=false` it returns `success=false` and writes nothing; plot with `scene` or `image` instead (or `prompt` when image generation is enabled).
- `debug` is a skill config, not a per-call argument. With `debug=true` the PNG is written to `output_dir` and `image_path` points to it; the file carries orientation/scale metadata that `image` understands.
- `output_name`, `overwrite`, `pixel_to_mm`, `line_width_mm`, and `supersample` tune the preview. An empty `output_name` selects the fixed slot `last_preview.png` and overwrites it; an explicit name keeps the normal overwrite rules.
- `scene` writes the same `last_preview.png` before moving when `debug=true`, so this tool is optional. Call it first when the preview should exist before planning the draw, then pass `skip_preview=true`.
- Preview failures never block drawing; `scene` reports them as warnings and continues.

### `image` (`robonix/skill/plot/image`)

Trace a PNG/JPEG/BMP/WebP file inside the allowed roots and draw it.

- `image_path` must resolve inside `image_dir` or `output_dir`; absolute paths outside those roots, `..`, symlink escapes, and unknown suffixes are rejected.
- `trace` selects the tracer (config `trace` provides the default):
  - `outline`: ink boundary via marching squares — silhouettes/filled art;
  - `skeleton`: ink centreline via Zhang-Suen thinning — line art/logos;
  - `lineart`: difference-of-Gaussians edges then skeleton — photos/greyscale;
  - empty string: use the config `trace` value;
  - `auto`: `skeleton` when PNG metadata orientation is `screen`, otherwise `outline`; `auto` never selects `lineart`.
- `dry_run=true` plans and validates without moving the machine.
- `orientation`: `auto` (default) honours preview metadata (screen upright, 1:1 mm scale) and draws metadata-less PNGs screen-upright too; `screen` forces upright; `paper` uses the raw raster mapping. `flip_y` mirrors the screen orientation when `auto` is used on a file without metadata. Rotation requires pre-rotating the file.
- `scale`: `< 0` auto-fits to paper, `0` uses metadata scale, `> 0` is an explicit millimetres-per-pixel factor.
- `flip_x`, `flip_y`, `invert`, `threshold`, `simplify_px`, `fill`, `margin_mm` adjust tracing. `workspace` can override the configured x/y rectangle for this call; pen heights always come from `config/plotter.yaml`.
- The primitive HOME routine runs before the move sequence unless `skip_home=true`; `auto_home=true` runs it again after a successful draw.

### `list_images` (`robonix/skill/plot/list_images`)

List drawable files under `image_dir` / `output_dir` (direct children only, not recursive), optionally filtered by a filename substring. Use it instead of guessing file paths.

## Motion parameters and homing

The hdu_cass_plc primitive has no speed parameter (speed is a PLC-side constant), and pen heights come from `config/plotter.yaml`. The primitive's MCP tools are available directly to Pilot/LLM:

- `move` — move to an ACS/MCS target (the primitive step used by this skill).
- `home` — home the machine on request.
- `get_state` — read measured position and status.
- `power_on` / `power_off` — enable/disable the axis group.

`home_before_draw` (config, default true) homes before each draw; `skip_home=true` suppresses it when the planner already called `home`. `auto_home` (config or per-call) performs homing after a successful job.

## Coordinates

- Units: millimetres; paper origin at the lower-left, +X right, +Y up.
- Drawable area and pen heights are read from `config/plotter.yaml` on activation; this skill hardcodes none of them. A request `workspace` overrides only x/y for that call; pen heights never come from the request.
- The skill validates every waypoint against the workspace before moving; an out-of-bounds plan returns `success=false` with no motion.
