# plot

Robonix skill for writing text, declarative scene drawing, prompt-to-image drawing, debug previews, and traced image drawing on a 3-axis pen plotter. It owns `robonix/skill/plot/*` and turns text, JSON scenes, generated PNGs, or existing images into pen-up/down waypoints for the hdu_cass_plc primitive.

The skill never talks TCP or PLC. It resolves the hdu_cass_plc primitive through Atlas.

## Capability surface

| Contract                            | Mode | Transport | Source / handler                                                                                                                                                              |
| ----------------------------------- | ---- | --------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `robonix/skill/plot/config`         | rpc  | MCP       | `config() → debug, imagegen_enabled, imagegen_ready, image_dir, output_dir, preview_name, home_before_draw`; read-only                                                        |
| `robonix/skill/plot/scene`          | rpc  | MCP       | `scene(spec, offset_x, offset_y, dry_run, auto_home, skip_home, skip_preview, workspace)`                                                                                     |
| `robonix/skill/plot/prompt`         | rpc  | MCP       | `prompt(prompt, output_name, overwrite, trace, size, flip, dry_run, auto_home, skip_home, workspace)`                                                                         |
| `robonix/skill/plot/render_preview` | rpc  | MCP       | `render_preview(spec, output_name, overwrite, pixel_to_mm, line_width_mm, supersample)`                                                                                       |
| `robonix/skill/plot/image`          | rpc  | MCP       | `image(image_path, orientation, trace, scale, offset_x, offset_y, threshold, invert, flip_x, flip_y, simplify_px, fill, margin_mm, dry_run, auto_home, skip_home, workspace)` |
| `robonix/skill/plot/list_images`    | rpc  | MCP       | `list_images(filter)`                                                                                                                                                         |
| `robonix/skill/plot/write`          | rpc  | MCP       | `write(text, font_size_mm, line_spacing, letter_spacing_mm, origin_x, origin_y, dry_run, auto_home, workspace)`                                                               |

Every motion tool validates the complete plan before moving. Out-of-workspace points, an empty plan, or more than `max_points` waypoints return `success=false` with no motion. `dry_run=true` returns counts and bounds without moving.

## Drawing policy

Call `config` before planning a drawing request. It exposes the runtime switches that the planner cannot otherwise see:

| Flag               | Meaning                                                                                                   |
| ------------------ | --------------------------------------------------------------------------------------------------------- |
| `debug`            | `render_preview` is enabled, and a non-dry-run `scene` writes `output_dir/last_preview.png` before moving |
| `imagegen_enabled` | `prompt` is enabled in config                                                                             |
| `imagegen_ready`   | `prompt` is enabled **and** has a base URL and model                                                      |
| `home_before_draw` | draw tools run the primitive HOME routine before the move sequence                                        |
| `preview_name`     | fixed preview filename (`last_preview.png`)                                                               |

Routing:

| Request                                          | Path                                                                                       |
| ------------------------------------------------ | ------------------------------------------------------------------------------------------ |
| Text (Chinese/English)                           | `write`                                                                                    |
| Structured/geometric (shapes, coordinates, JSON) | `home` → `render_preview` (only if `debug=true`) → `scene`                                 |
| Free-form/illustrative and `imagegen_ready=true` | `home` → `prompt`; on failure, author a simple declarative scene and continue with `scene` |

Pass `skip_home=true` after `home` and `skip_preview=true` after `render_preview`. The skill still enforces home/preview when the flags are missing, so the plan remains advisory rather than a hard requirement. Preview failures are warnings and never block drawing.

## `write`

Converts Chinese/English text into pen-up/down waypoints and executes them through the hdu_cass_plc primitive.

- `text` (string, required): ASCII `A-Z a-z 0-9`, space, newline, and the 3755 GB2312 level-1 hanzi in the vendored single-stroke font.
- **Punctuation is not supported** (fullwidth CJK punctuation such as fullwidth commas, periods, question/exclamation marks, colons, semicolons, and enumeration commas, and ASCII equivalents); such characters return `success=false` instead of being silently dropped. Strip or replace them before calling.
- Layout fields (millimetres): `font_size_mm` (cap height, default 10.0, minimum 2.0), `line_spacing` (multiplier, default 1.5), `letter_spacing_mm` (default 0.5), `origin_x` (default 5.0), `origin_y` (baseline of the first line; `0`/negative uses the configured default, where a negative config selects the top-aligned default at the workspace top).
- Numeric fields use `0` as "use the configured default" sentinel.
- `dry_run=true` returns the waypoint count and bounding box without moving.
- `auto_home=true` (or config `auto_home`) runs the primitive home routine after a successful write.
- `workspace` overrides only the drawable x/y rectangle; pen heights always come from `config/plotter.yaml`.

```text
text
  ├─ ASCII A-Z a-z 0-9 ──→ geometry/hershey_simplex.py (single-stroke vector font)
  └─ 3755 GB2312 level-1 hanzi ─→ geometry/hanzi_data.py (stroke medians)
                │
                ▼
geometry/text.py   scale (cap height = font_size_mm), letter spacing, line
                   spacing, cursor, overflow checks
                │
                ▼
plot/text.py       Workspace / TextOptions → geometry TextConfig → absolute (x, y, z)
                │
                ▼
plot/plan.py       dedupe → workspace / pen-height checks → max_points → bounds
                │
                ▼
plot/primitive_client.py   one MCS Move per waypoint → hdu_cass_plc primitive
```

There is no left/centre/right alignment; horizontal placement is `origin_x`.

## `scene`

The primary tool for structured drawings. The scene is never rasterised for plotting and is never contour-traced: every stroke/shape becomes exactly one pen-down polyline, so a line is drawn once instead of as two parallel outline sides. Shapes are sampled polylines: circles use 128 points and arcs roughly 5-degree steps (up to 256 segments). `width_mm` is ignored for plotting because the pen tip defines the line width.

```json
{
  "width_mm": 180,
  "height_mm": 150,
  "strokes": [
    [[10, 10], [20, 20], [30, 10]],
    {"points": [[40, 40], [50, 50]], "width_mm": 0.5, "closed": false}
  ],
  "shapes": [
    {"type": "line",     "x1": 10, "y1": 10, "x2": 90, "y2": 10},
    {"type": "polyline", "points": [[10, 20], [20, 30]], "closed": false},
    {"type": "polygon",  "points": [[10, 20], [20, 30], [30, 20]]},
    {"type": "rect",     "x": 10, "y": 10, "w": 40, "h": 20},
    {"type": "circle",   "cx": 90, "cy": 75, "r": 30},
    {"type": "ellipse",  "cx": 90, "cy": 75, "rx": 40, "ry": 20},
    {"type": "arc",      "cx": 90, "cy": 75, "r": 30,
     "start_deg": 0, "end_deg": 180}
  ]
}
```

- Canvas coordinates are millimetres; origin at the lower-left, +X right, +Y up. `offset_x` / `offset_y` translate the canvas inside the workspace.
- `strokes` are drawn first, then `shapes`, in list order. Strokes and `polyline`/`path` may set `width_mm` and `closed`; `polygon`, `rect`, `circle`, `ellipse` are inherently closed, while `line` and `arc` are open.
- Only line art: no fills, colours, gradients, or text (use `write` for text).
- `width_mm` / `height_mm` are optional and default to the effective workspace size; when supplied they must fit the workspace.
- `workspace` overrides only the drawable x/y rectangle; an all-zero or invalid x/y rectangle falls back to config, and pen heights always come from `config/plotter.yaml`.
- `dry_run=true` never homes and never writes a preview.
- Unless `skip_home=true`, HOME runs before the move sequence; `home_before_draw: false` disables it globally. `auto_home` homes again after a successful draw.
- With `debug=true`, a non-dry-run draw also renders the same scene to `output_dir/last_preview.png` before moving, unless `skip_preview=true`. Preview failures are reported in `message` and never block drawing.
- Scene size is bounded by `max_points`, `generate_max_strokes`, and `generate_max_points`.

## `render_preview`

Renders the same JSON scene to a black-on-white line-art PNG.

- Enabled only when the config has `debug: true`. With `debug: false` it returns `success=false` and writes nothing.
- An empty `output_name` selects the fixed slot `last_preview.png` and overwrites it; an explicit name keeps the normal `overwrite` rules.
- The PNG is written only inside `output_dir` and carries orientation/scale metadata that `image` understands.
- `scene` writes the same `last_preview.png` automatically when `debug=true`, so this tool is optional. Call it first when the preview must exist before the draw is planned, then pass `skip_preview=true`.
- It does not move the machine, so there is no `dry_run`; validation is the same as for `scene`.

## `prompt`

Generates an image from a text prompt and draws it. This is the preferred path for free-form/illustrative requests when `imagegen_ready=true`; use `scene` when the request specifies exact geometry or JSON.

```text
prompt
  → POST {imagegen_base_url}/images/generations   (OpenAI-compatible)
  → decode b64_json or download the returned URL
  → normalise to RGB PNG, write it into output_dir
  → image(trace=lineart) → waypoints → primitive
```

- **Disabled by default.** Requires `imagegen_enabled: true`, a non-empty `imagegen_base_url`, and a model. Disabled or misconfigured calls return `success=false` without any network request. Check `imagegen_ready` first.
- Every successful generation writes the PNG into `output_dir` **before** tracing. If tracing or drawing later fails, the file remains.
- `trace` defaults to `lineart`; `skeleton`, `outline`, and `auto` can be requested.
- Generated PNGs are tagged screen-upright and drawn that way by default; `flip=true` selects the raw paper-raster direction (vertically mirrored).
- `dry_run=true` still generates the PNG and plans waypoints, but does not move the machine.
- On failure, fall back to `scene` with a simple scene authored from the request; do not retry the same prompt.
- HOME runs before the move sequence unless `skip_home=true`; `auto_home` homes after a successful draw.
- `imagegen_prompt_suffix` appends style words to every prompt, for example `"high contrast, clean white background, black line art, no text"`.

This is a separate text-to-image service, not the Pilot's VLM. The VLM can read images but cannot generate them.

## `image`

Traces a PNG/JPEG/BMP/WebP file inside the allowed roots and draws it.

```text
image
  → path validation (image_dir / output_dir only)
  → grayscale → binarise (Otsu, explicit threshold, or DoG for lineart)
  → trace according to `trace`
  → fit_to_paper (aspect-preserving) or explicit scale + offset
  → absolute (x, y, z) waypoints
  → plan validation → point-by-point MCS move
```

| `trace`    | Algorithm                                                                 | Best for                                                           |
| ---------- | ------------------------------------------------------------------------- | ------------------------------------------------------------------ |
| `outline`  | Marching squares on the ink boundary, then Douglas-Peucker                | silhouettes and filled shapes; line art becomes two parallel sides |
| `skeleton` | Zhang-Suen thinning to the ink centreline, then Douglas-Peucker           | line art, logos, handwriting; one pen stroke per line              |
| `lineart`  | Difference-of-Gaussians edges with a hysteresis threshold, then thinning  | photos and grey artwork; produces line art instead of filled blobs |
| `""`       | use `config.trace`                                                        | configured default                                                 |
| `auto`     | `skeleton` when PNG metadata orientation is `screen`, otherwise `outline` | never auto-selects `lineart`                                       |

`lineart` sensitivity is controlled by `trace_lineart_sigma` and `trace_lineart_detail` (strong threshold = mean + detail × standard deviation; lower keeps more edges). `trace_spur_px` removes short spurs, `trace_min_length_mm` drops short isolated polylines, and `trace_bridge_px` joins nearby endpoints into one stroke. If output is dashed, raise `trace_bridge_px` (3 → 6) or lower `trace_lineart_detail`.

Unless `skip_home=true`, HOME runs before the move sequence. `auto_home` homes after a successful draw. `dry_run=true` validates and plans without moving.

Prefer `scene` for scenes. `render_preview → image` still pays for rasterisation and thinning even though `trace=auto` selects `skeleton`.

## `list_images`

Lists drawable files directly under `image_dir` and `output_dir` (not recursive), optionally filtered by a filename substring. Use it before `image` instead of guessing paths.

## `config`

Read-only. Returns the policy flags above plus `image_dir`, `output_dir`, `preview_name`, and `home_before_draw`. It never moves the machine and never writes files.

## File roots and path policy

- `image_dir` defaults to `images/` under the resolved base directory; `output_dir` defaults to the same directory.
- Both are read roots. `output_dir` is the only write root: previews and generated images are written there.
- Relative paths resolve against `ROBONIX_WORKSPACE` when set, then `RBNX_INVOCATION_CWD` (the deployment manifest directory), then the deployment root found by walking up to `robonix_manifest*.yaml`, and finally the package root for a standalone checkout.
- Absolute paths are accepted only when they resolve inside a read root. `..`, symlink escapes, unknown suffixes, and missing files are rejected.
- `list_images` lists direct children only.

## Orientation and scale

`image` does not understand image content; it traces pixels.

| Input                                      | Default behavior                                                                                            |
| ------------------------------------------ | ----------------------------------------------------------------------------------------------------------- |
| PNG produced by `render_preview` / `scene` | `robonix_orientation=screen`; drawn upright at the stored millimetre scale; `trace=auto` selects `skeleton` |
| Third-party PNG, no metadata               | drawn screen-upright (as displayed), auto-fitted to paper                                                   |
| Third-party PNG, with metadata             | metadata orientation and scale are honoured                                                                 |

`orientation` values:

- `""` / `"auto"`: metadata first; otherwise screen-upright and auto-fit.
- `"screen"`: force screen-upright (`flip_y=true`).
- `"paper"`: force the raw raster mapping (`flip_y=false`).

`scale` values:

- `< 0`: force auto-fit, ignoring metadata scale.
- `= 0`: use metadata scale when present, otherwise auto-fit.
- `> 0`: explicit millimetres per pixel; `offset_x` / `offset_y` become the placement origin in millimetres.

`flip_x` always works independently. `flip_y` mirrors the screen orientation only in `orientation=auto` on a file without metadata. Rotation is not a parameter: rotate the file beforehand.

Preview PNG `tEXt` metadata:

| Key                                           | Meaning                        |
| --------------------------------------------- | ------------------------------ |
| `robonix_orientation`                         | `screen` (currently always)    |
| `robonix_pixel_to_mm`                         | millimetres per pixel          |
| `robonix_width_mm` / `robonix_height_mm`      | canvas size                    |
| `robonix_offset_x_mm` / `robonix_offset_y_mm` | canvas offset in the workspace |

## Coordinates and pen heights

- Units: millimetres; paper origin at the lower-left, +X right, +Y up.
- The drawable area (`x_min`..`x_max`, `y_min`..`y_max`) and pen heights (`z_up`/`z_down`) are read from `config/plotter.yaml` on activation (`get_geometry()`); this skill hardcodes none of them. If the lookup fails, activation degrades to the configured fallback workspace (or all-zero, which rejects plans). Lookup order: absolute path, `$ROBONIX_WORKSPACE`, deployment root (walking up to `robonix_manifest*.yaml`), `$RBNX_INVOCATION_CWD`, cwd, package root.
- The skill encodes `z_up` / `z_down` into every waypoint; the PLC uses the per-point `z`.

## Boot ordering

This skill must come **after** the hdu_cass_plc primitive (`primitive-hdu-cass-plc-rbnx`) in the deployment manifest. Activation resolves `robonix/primitive/hdu_cass_plc/{move,home}`; if they are missing it returns `Deferred` and retries on the next MCP call.

## Driver-init lifecycle

`scripts/start.sh` execs the package-local `.venv/bin/python -u -m plot.main`.

1. `CMD_INIT`: parse and validate config, image roots, and preview settings; no primitive connection.
2. `CMD_ACTIVATE`: resolve the two primitive contracts through Atlas, then read `config/plotter.yaml` once to refresh the workspace and pen heights.
3. `CMD_DEACTIVATE` / `CMD_SHUTDOWN`: close the gRPC channels.

## Layout

```text
plot/
├── package_manifest.yaml
├── pyproject.toml                       # package-local .venv dependencies
├── config/plotter.example.yaml          # deployment geometry template
├── capabilities/
│   ├── config.v1.toml
│   ├── render_preview.v1.toml
│   ├── scene.v1.toml
│   ├── prompt.v1.toml
│   ├── image.v1.toml
│   ├── list_images.v1.toml
│   ├── write.v1.toml
│   ├── lib/plot/{srv,msg}/...           # Config, Draw*, GenerateImage, ListImages, WriteText, Workspace
│   ├── lib/hdu_cass_plc/srv/...         # mirrored primitive IDL (consume-only)
│   └── primitive/hdu_cass_plc/...       # mirrored, consume-only contracts
├── plot/
│   ├── main.py                          # MCP tools + lifecycle
│   ├── text.py                          # Workspace/TextOptions → geometry → waypoints
│   ├── scene.py                         # declarative scene → waypoints
│   ├── generate.py                      # preview renderer + scene parser
│   ├── image.py                         # PNG → waypoints (outline/skeleton/lineart)
│   ├── imagegen.py                      # OpenAI-compatible image client
│   ├── trace.py                         # skeleton / line-art algorithms
│   ├── metadata.py                      # PNG orientation/scale hints
│   ├── paths.py                         # image roots and preview naming
│   ├── plan.py                          # dedupe, validation, bounds
│   ├── primitive_client.py              # Atlas discovery + gRPC calls
│   └── geometry/                        # vendored image + trajectory + text + plotter.yaml reader
├── scripts/{build,start}.sh              # build.sh downloads upstream font data
├── tests/                               # unit tests; no running stack/PLC needed
├── CAPABILITY.md / config.spec / LICENSE / THIRD_PARTY_NOTICES.md / .gitignore
└── licenses/ARPHICPL.TXT                # generated at build time
```

The mirrored `capabilities/primitive/hdu_cass_plc/*` files exist only so `rbnx codegen --mcp` emits the stubs this skill calls. They are **not** listed in `package_manifest.yaml`, so Atlas does not treat the skill as a provider.

## Config

Deployment config lives in the `plot` skill `config` block of the robot deployment manifest (robot-hdu-cartesian). Full defaults and constraints are in [`config.spec`](config.spec). Copy `config/plotter.example.yaml` to the deployment repository's `config/plotter.yaml` (or a package-local `config/plotter.yaml` for standalone development).

```yaml
# Drawable area and pen heights are NOT configured here. They are read
# on activation from config/plotter.yaml in the deployment repository
# (template: config/plotter.example.yaml).
font_size_mm: 10.0     # cap height; minimum 2.0 mm
line_spacing: 1.5      # baseline-to-baseline = font_size_mm * line_spacing
letter_spacing_mm: 0.5
origin_x: 5.0          # left edge of the text origin
origin_y: -1.0         # negative -> default: block top-aligned at workspace top
image_dir: images          # read root (deployment-root relative)
output_dir: ""             # empty -> same as image_dir; the only write root
debug: false               # example; config.spec default false (deployment manifest uses false)
home_before_draw: true     # example value; config.spec default true
auto_home: true            # example value; config.spec default false
imagegen_enabled: false
imagegen_base_url: ""      # OpenAI-compatible, e.g. http://127.0.0.1:8000/v1
imagegen_model: ""
imagegen_api_key: ""       # or IMAGE_GEN_API_KEY / OPENAI_API_KEY
imagegen_size: "1024x768"  # example value; config.spec default 1024x1024
imagegen_timeout_s: 120.0
imagegen_prompt_suffix: ""
trace: auto                # auto / outline / skeleton / lineart
simplify_px: 1.5
image_margin_mm: 5.0
image_fill: 0.8
trace_lineart_sigma: 1.2
trace_lineart_detail: 1.0
trace_spur_px: 2.0
trace_min_length_mm: 1.0
trace_bridge_px: 3.0
generate_pixel_to_mm: 0.25
generate_line_width_mm: 0.5
generate_supersample: 2
resolve_timeout_s: 60.0
max_points: 50000
trajectory_timeout_s: 600.0
```

Per-call MCP fields override the config; `0` / negative sentinels are documented in each `.srv`. The hdu_cass_plc primitive has no speed parameter (speed is a PLC-side constant), and this skill never sends motion parameters. A supplied `workspace` overrides only the drawable x/y rectangle; pen heights always come from `config/plotter.yaml`. An optional `workspace:` mapping in config is only a fallback when `plotter.yaml` cannot be loaded (`x_min`, `x_max`, `y_min`, `y_max`, `z_up`, `z_down`).

## Build / run standalone

This repository is self-contained: `pyproject.toml` declares its dependencies (`numpy`, `Pillow`, `grpcio`, `protobuf`, `mcp`, `fastmcp`, `pyyaml`) and `scripts/build.sh` creates/uses a package-local `.venv`, installs the package plus `[dev]` and `$(rbnx path robonix-api)`, and runs `rbnx codegen`. `scripts/start.sh` runs the skill with that `.venv`.

```bash
bash scripts/build.sh
.venv/bin/python -m pytest tests -q
rbnx build -p .                             # validate + build through rbnx
```

`rbnx boot` launches the skill from a deployment manifest. To run it manually:

```bash
ROBONIX_ATLAS=127.0.0.1:50051 bash scripts/start.sh
```

Tests cover text layout (Hershey ASCII, hanzi), path policy, standalone and deployment-root path resolution, scene validation, preview naming, PNG metadata, orientation/scale mapping, direct-scene waypoints, skeleton/lineart tracing, the image-generation client, workspace merging, and waypoint validation. They need Python packages `grpcio`, `grpcio-tools`, and `robonix_api` (installed by `scripts/build.sh`) but no running Robonix stack and no PLC. End-to-end checks need the primitive, a real PLC, and — for `prompt` — a reachable image service.

## Verification

```bash
rbnx caps | grep skill/plot
# Expected: plot provider with
#   robonix/skill/plot/{config,scene,prompt,render_preview,
#                       image,list_images,write}
```

Suggested checks, in order:

1. `write "Hello XYZ"` with `dry_run=true` — point count and bounds, no motion.
2. `scene` with `dry_run=true` — point count and bounds, no motion.
3. `render_preview` with `debug=true` — `images/last_preview.png` exists.
4. `scene` of a small shape — `last_preview.png` is rewritten before motion when `debug=true`.
5. `list_images` — confirms the filenames visible to `image`.
6. `image` with `dry_run=true`, then trace a small file for real.

## Known limits

- Text: no punctuation and no hanzi outside the 3755 level-1 set; no alignment modes (position with `origin_x` / `origin_y`).
- Scenes are line art only: no fills, colours, gradients, or text. Use `write` for text.
- `scene` ignores `width_mm` for plotting; the physical pen defines the stroke width.
- `outline` traces the ink boundary, so line art becomes two parallel sides.
- `lineart` extracts edges; it does not reproduce shading or greyscale.
- `skeleton` on filled regions produces a centreline, not the filled shape.
- Rotation is not a parameter; pre-rotate the file.
- No per-point speed or pressure control.
- `prompt` depends on an external image service and never uses the VLM for generation.
- There is no STOP command. A failed job leaves the pen where it stopped; home before retrying.
- Power loss discards the absolute position; home manually before the next job.

## License

MIT. See [LICENSE](LICENSE).

The vendored Chinese stroke data (`plot/geometry/hanzi_data.py`) is derived from hanzi-writer-data / Arphic fonts under the Arphic Public License; see [`licenses/ARPHICPL.TXT`](licenses/ARPHICPL.TXT).

## Upstream data

The third-party font tables are not vendored in this repository. They are downloaded and generated during [`scripts/build.sh`](scripts/build.sh), which verifies every download against a pinned SHA-256 digest and caches archives under `rbnx-build/upstream/` (removed by `RBNX_BUILD_CLEAN=1`). The generated outputs are git-ignored:

| Generated file                     | Upstream                                                                                                                                               | Version / pin                                     | License               |
| ---------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------- | --------------------- |
| `plot/geometry/hanzi_data.py`      | [`hanzi-writer-data`](https://www.npmjs.com/package/hanzi-writer-data) npm tarball `hanzi-writer-data-2.0.1.tgz` (stroke medians from Make Me a Hanzi) | 2.0.1                                             | Arphic Public License |
| `plot/geometry/hershey_simplex.py` | [`techninja/hersheytextjs`](https://github.com/techninja/hersheytextjs) `hersheytext.json`, `futural` font                                             | commit `262f4782cd412ee539eb43d4d9d9b92562d7590b` | Public domain         |
| `licenses/ARPHICPL.TXT`            | `package/ARPHICPL.TXT` inside the `hanzi-writer-data` tarball                                                                                          | 2.0.1                                             | Arphic Public License |

- `hanzi_data.py` contains the 3755 GB2312 level-1 hanzi stroke medians as `"M x,y L x,y ..."` paths (1024-unit grid).
- `hershey_simplex.py` contains the single-stroke `futural` glyphs for ASCII `0-9 A-Z a-z`; punctuation and other characters are intentionally omitted.
- To regenerate the tables manually, run `bash scripts/build.sh` (or rerun with `RBNX_BUILD_CLEAN=1`).
