# Runtime config accepted by the plot skill.
#
# This file documents the mapping passed as this package's `config:` value in
# robonix_manifest.yaml. Missing keys use the defaults below. Per-call MCP
# fields override these values; fields left at 0 / negative fall back to
# config as documented in each .srv.
#
# Everything is millimetres, matching the PLC and the paper frame.

config:
  # Workspace geometry (drawable area + pen heights) is read on activation
  # from the deployment repository's config/plotter.yaml (template:
  # config/plotter.example.yaml, also shipped in this repo). It is NOT
  # configured here; an optional `workspace:` mapping in config is only a
  # fallback used when that file is missing or malformed (the skill logs an
  # error) and accepts keys:
  #   x_min, x_max, y_min, y_max, z_up, z_down  (all floats, default 0.0)

  # ── write defaults ─────────────────────────────────────────────────
  # float mm >= 2.0, default: 10.0. Cap height of the text.
  font_size_mm: 10.0

  # float multiplier >= 1.0, default: 1.5. Baseline-to-baseline distance
  # = font_size_mm * line_spacing.
  line_spacing: 1.5

  # float mm >= 0, default: 0.5. Extra gap after every glyph.
  letter_spacing_mm: 0.5

  # float mm, default: 5.0. Left edge of the text origin.
  origin_x: 5.0

  # float mm, default: -1.0 (sentinel). Negative means "top-aligned default":
  # the top edge of the text block sits at the workspace top and lines
  # flow downward. A value >= 0 is the baseline of the first line.
  origin_y: -1.0

  # ── motion ─────────────────────────────────────────────────────────
  # The hdu_cass_plc primitive has no speed parameter: motion speed and
  # acceleration are PLC-side constants. This skill only sends one MCS
  # `move` per waypoint, blocking until PLC ACK.
  #
  # Pen heights (z_up/z_down) are planning geometry: they come from
  # config/plotter.yaml (never from a per-call workspace) and are encoded into
  # each waypoint's z.

  # bool, default: false. If true, run the primitive home routine after
  # every successful draw or write. The per-call auto_home flag ORs with
  # this.
  auto_home: false

  # bool, default: true. If true, scene/image/prompt run the
  # primitive HOME routine before sending a trajectory. home remains
  # a separate MCP tool: a planner that already homed should pass
  # skip_home=true so the routine is not repeated. auto_home above still
  # runs after a successful draw.
  home_before_draw: true

  # ── file roots ─────────────────────────────────────────────────────
  # image and list_images read only these directories; render_preview
  # writes normal output only to output_dir. Relative paths are resolved
  # against ROBONIX_WORKSPACE when set, otherwise the deployment root (the
  # directory containing robonix_manifest*.yaml, else the package root for a
  # standalone checkout). The default is <base>/images.
  image_dir: images

  # Empty means "same as image_dir". output_dir is always readable, so a
  # generated PNG can be passed straight back to the image tool.
  output_dir: ""

  # bool, default: false. Preview switch.
  # When true, render_preview is enabled and every non-dry_run scene
  # also writes last_preview.png into output_dir before moving (unless the
  # call sets skip_preview=true). Preview failures are reported as warnings
  # and never block drawing. When false, render_preview returns success=false
  # and writes nothing; scene stays side-effect free.
  # scene dry_run=true never renders a PNG.
  debug: false

  # ── prompt / image generation ─────────────────────────────────
  # bool, default: false. Enables the prompt tool, which asks an
  # OpenAI-compatible image service for a PNG and then traces it with
  # image. When false, prompt returns success=false without any
  # network request; scene/image remain fully available.
  imagegen_enabled: false

  # string, default: "". OpenAI-compatible base URL, e.g.
  # http://127.0.0.1:8000/v1. prompt POSTs to
  # <base>/images/generations; a full .../images/generations URL is also
  # accepted. Required when imagegen_enabled=true.
  imagegen_base_url: ""

  # string, default: "". Model name sent as "model" (e.g. dall-e-3,
  # flux-1.1-pro, or a local SD alias). Required when imagegen_enabled=true.
  imagegen_model: ""

  # string, default: "". Bearer token for the image service. When empty,
  # IMAGE_GEN_API_KEY / OPENAI_API_KEY from the environment are tried.
  imagegen_api_key: ""

  # string, default: "1024x1024". "size" passed to the service; the
  # per-call prompt.size field overrides it. Empty omits the field.
  imagegen_size: "1024x1024"

  # float seconds, default: 120.0, 1..1800. Timeout for the generation
  # request and for downloading an image URL returned by the service.
  imagegen_timeout_s: 120.0

  # string, default: "". Appended to every prompt as ", <suffix>".
  # Useful for pen-friendly output, e.g.
  # "high contrast, clean white background, black line art, no text".
  imagegen_prompt_suffix: ""

  # list: suffixes accepted as drawable images (case-insensitive).
  allowed_image_suffixes: [".png", ".jpg", ".jpeg", ".bmp", ".webp"]

  # int >= 1, default: 200. Cap on list_images results.
  max_list_images: 200

  # ── image defaults ────────────────────────────────────────────
  # float pixels, default: 1.5. Douglas-Peucker tolerance on traced
  # outlines/skeletons. 0 disables simplification; negative uses this value.
  simplify_px: 1.5

  # float mm, default: 5.0. Margin used by the automatic fit-to-paper.
  # Ignored when a positive scale or embedded metadata scale is used.
  image_margin_mm: 5.0

  # float 0..1, default: 0.8. Fraction of the paper the fitted image may
  # occupy, preserving aspect ratio. Ignored for 1:1 draws.
  image_fill: 0.8

  # string, default: "auto". Default tracing strategy for image.
  #   auto      skeleton for PNGs written by render_preview (they carry
  #             Robonix metadata), outline for third-party images
  #   outline   ink boundary via marching squares — silhouettes/filled art
  #   skeleton  ink centreline via Zhang-Suen thinning — line art
  #   lineart   difference-of-Gaussians edges then skeleton — photos
  # The per-call image.trace field overrides this value.
  trace: "auto"

  # float >= 0.1, default: 1.2. Gaussian sigma for the lineart edge filter.
  trace_lineart_sigma: 1.2

  # float 0..10, default: 1.0. lineart threshold in standard deviations
  # above the mean DoG response. Lower keeps more edges (and noise).
  # Weak edge pixels connected to strong ones are kept (hysteresis), so a
  # continuous contour is not cut where contrast dips.
  trace_lineart_detail: 1.0

  # float pixels, default: 2.0. Endpoint-peeling passes that prune short
  # skeleton spurs. Also trims the tip of every open line by this amount.
  trace_spur_px: 2.0

  # float mm, default: 1.0. Drop traced polylines shorter than this after
  # simplification. Removes raster noise and tiny skeleton loops.
  trace_min_length_mm: 1.0

  # float pixels, default: 3.0. Join neighbouring traced polylines whose
  # endpoints are at most this far apart. Fragmented skeletons otherwise
  # lift the pen at every gap, which looks dashed. 0 disables joining.
  trace_bridge_px: 3.0

  # ── preview renderer defaults ──────────────────────────────────────
  # Used by render_preview (debug=true) and by scene when parsing a
  # scene (scene size limits and the default canvas).
  # Default canvas when the JSON scene omits width_mm/height_mm. 0 means
  # "use the drawable area from config/plotter.yaml". Any positive
  # value must fit inside the drawable area from config/plotter.yaml.
  generate_default_width_mm: 0.0
  generate_default_height_mm: 0.0

  # float mm per pixel, default: 0.25 (4 px/mm). 180 x 150 mm -> 720 x
  # 600 px. Smaller values give smoother outlines at the cost of PNG size.
  generate_pixel_to_mm: 0.25

  # float mm, default: 0.5. Ink width in the PNG. Thin lines are easier
  # for the outline tracer to turn into a single pen path.
  generate_line_width_mm: 0.5

  # int 1..4, default: 2. Supersampling factor before LANCZOS downscale.
  generate_supersample: 2

  # int, default: 4096. Reject a PNG whose width or height exceeds this.
  generate_max_pixels: 4096

  # int bytes, default: 1048576. Reject an oversized JSON scene string.
  generate_max_spec_bytes: 1048576

  # int, default: 20000. Reject scenes with more strokes/shapes.
  generate_max_strokes: 20000

  # int, default: 200000. Reject scenes with more source points.
  generate_max_points: 200000

  # ── limits and timeouts ────────────────────────────────────────────
  # float seconds, default: 60.0. How long activation waits for the
  # primitive contracts to appear in Atlas.
  resolve_timeout_s: 60.0

  # int, default: 50000. Reject a trajectory plan larger than this before
  # moving. Generated line art is traced, so dense scenes can exceed this.
  # scene shares this limit (and generate_max_strokes/points for the
  # scene size). It does not need a PNG; a debug preview is written only
  # when debug=true unless skip_preview=true.
  max_points: 50000

  # float seconds, default: 600.0. Timeout applied to each move RPC and to
  # the home RPC; a job with N waypoints can take up to N × this value (the
  # primitive also has its own per-move ACK timeout). The key name is retained
  # for compatibility with existing deployment manifests.
  trajectory_timeout_s: 600.0
