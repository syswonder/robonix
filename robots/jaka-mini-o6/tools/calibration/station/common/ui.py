# Description: page shell + step base class (ported from agilex common/ui.py).
#
# A "step" is one stage of the calibration flow (intrinsics, hand-eye, verify…): a page + action endpoints + an artifact summary.
# app.py only mounts steps; each step's internals live in steps/.
from flask import Response, jsonify

from common.camera import mjpeg_stream

STYLE = """<style>
:root { color-scheme: dark; }
* { box-sizing: border-box; }
body { font-family: system-ui, -apple-system, "Noto Sans SC", sans-serif;
       background: #14161a; color: #e6e6e6; margin: 0; }
header { display: flex; align-items: center; gap: 18px; padding: 12px 20px;
         background: #1c1f24; border-bottom: 1px solid #2b3038; flex-wrap: wrap; }
header .brand { font-weight: 600; color: #fff; text-decoration: none; }
nav a { color: #9fb0c0; text-decoration: none; margin-right: 12px; font-size: 14px; }
nav a.on { color: #4fd1a5; font-weight: 600; }
main { max-width: 1180px; margin: 0 auto; padding: 20px; }
h1 { font-size: 20px; margin: 0 0 4px; }
h2 { font-size: 16px; margin: 20px 0 8px; }
.desc { color: #9aa4b0; font-size: 14px; margin-bottom: 16px; }
.grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(320px, 1fr)); gap: 14px; }
.card { background: #1c1f24; border: 1px solid #2b3038; border-radius: 8px; padding: 16px; }
.card h3 { margin: 0 0 6px; font-size: 16px; }
.card .lines { font-size: 13px; color: #9aa4b0; white-space: pre-wrap; min-height: 3em; }
.card a { color: #4fd1a5; text-decoration: none; }
.tag { font-size: 12px; padding: 2px 8px; border-radius: 10px; background: #2b3038; color: #9fb0c0; }
.tag.ok { background: #17402f; color: #6ee7b7; }
.row { display: flex; gap: 16px; flex-wrap: wrap; align-items: flex-start; }
.col { flex: 1 1 420px; min-width: 320px; }
img.stream { width: 100%; background: #000; border: 1px solid #2b3038;
             border-radius: 6px; display: block; cursor: crosshair; }
button { padding: 9px 16px; font-size: 14px; margin: 0 8px 8px 0; cursor: pointer;
         border: 1px solid #37404b; border-radius: 6px; background: #232830; color: #e6e6e6; }
button:hover { background: #2b3038; }
button.primary { background: #1f6f54; border-color: #2a8a6a; color: #fff; }
button.danger { background: #5a2226; border-color: #7d3037; color: #ffd9db; }
button:disabled { opacity: .5; cursor: not-allowed; }
input, select { padding: 7px 10px; background: #232830; color: #e6e6e6;
                border: 1px solid #37404b; border-radius: 6px; }
.status { margin: 12px 0; padding: 10px 14px; background: #1c1f24; border-left: 4px solid #f0a94a;
          border-radius: 6px; font-size: 14px; white-space: pre-wrap; }
.status.ok { border-left-color: #4fd1a5; }
.status.err { border-left-color: #d9534f; }
.mono { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 13px;
        background: #101216; padding: 10px 12px; border-radius: 6px; overflow-x: auto;
        white-space: pre-wrap; color: #b8c4d0; }
.kv { font-size: 13px; color: #9aa4b0; line-height: 1.7; }
.kv b { color: #e6e6e6; font-weight: 600; }
</style>"""

# Hardware ownership banner + buttons shared by all pages (who holds camera/arm, one-click takeover/end).
# "End this step" must be exposed in this deployment: while the station holds the camera, rbnx boot's camera primitive
# fails the whole stack after the 30s sentinel timeout (see README). The button only appears on step pages — the overview
# has no "this step", so it would only send an invalid release (empty owner).
RIG_SCRIPT = """
<div id="rig" class="status err" hidden></div>
<div id="camerr" class="status err" hidden></div>
__RELEASE_BUTTON__
<script>
const STEP = __ACTIVE__;
async function rigTick() {
  try {
    const s = await (await fetch("/api/rig")).json();
    const el = document.getElementById("rig");
    if (s.owner && s.owner !== STEP) {
      el.hidden = false;
      el.innerHTML = "'" + s.owner + "' is using the camera/arm (only one step at a time)."
        + " Go to that page and click 'end this step', or <button onclick='rigTake()'>force takeover</button>";
    } else if (!STEP) {
      el.hidden = true;      // overview has no "this step": ownership/release status is in the top status bar
    } else if (!s.owner && s.released) {
      el.hidden = false;
      el.innerHTML = "This step has ended (camera/arm released). Click any action on the page (capture/select/record) to restart.";
    } else { el.hidden = true; }
    // If the camera fails, say why instead of spinning an empty frame
    const ce = document.getElementById("camerr");
    if (s.camera_error) {
      ce.hidden = false;
      ce.textContent = "camera: " + s.camera_error;
    } else { ce.hidden = true; }
  } catch (e) {}
}
async function rigPost(url, extra) {
  return fetch(url, { method: "POST", headers: { "Content-Type": "application/json" },
                      body: JSON.stringify(Object.assign({ owner: STEP }, extra || {})) });
}
async function rigTake() { await rigPost("/rig/take"); rigTick(); }
async function rigRelease() {
  const r = await rigPost("/rig/release");
  let j = {};
  try { j = await r.json(); } catch (e) {}
  if (j.ok) { location.href = "/"; return; }   // release ok: back to overview, MJPEG connection drops
  rigTick();
}
setInterval(rigTick, 2000);
rigTick();
</script>
"""


def page(title: str, body: str, steps, active: str = "", site: str = "Calibration Station") -> str:
    """Wrap a page in the common shell (top nav from step list, hardware ownership banner at the bottom)."""
    nav = "".join(
        f'<a class="{"on" if cls.name == active else ""}" href="/{cls.name}">{cls.title}</a>'
        for cls in steps
    )
    release_button = (
        "<p><button onclick='rigRelease()'>End this step (release camera/arm)</button></p>"
        if active else ""
    )
    return (
        f'<!doctype html><html lang="en"><head><meta charset="utf-8">'
        f'<meta name="viewport" content="width=device-width, initial-scale=1">'
        f"<title>{site} · {title}</title>{STYLE}</head><body>"
        f'<header><a class="brand" href="/">{site}</a><nav>{nav}</nav></header>'
        f"<main>{body}"
        f"{RIG_SCRIPT.replace('__ACTIVE__', repr(active)).replace('__RELEASE_BUTTON__', release_button)}"
        f"</main></body></html>"
    )


def card_html(step) -> str:
    """Home card. Steps whose preconditions are not met get no "enter" link; the reason is shown on the card."""
    summary = step.summary()
    lines = "".join(f"{line}\n" for line in summary.get("lines", []))
    blocked = step.guard()
    if blocked:
        return (f'<div class="card"><h3>{step.title} <span class="tag">unavailable</span></h3>'
                f'<div class="lines">{lines}</div>'
                f'<p class="kv">{blocked}</p></div>')
    done = summary.get("ok")
    tag = f'<span class="tag{" ok" if done else ""}">{"done" if done else "todo"}</span>'
    return (f'<div class="card"><h3>{step.title} {tag}</h3>'
            f'<div class="lines">{lines}</div>'
            f'<p><a class="brand" href="/{step.name}">enter →</a></p></div>')


def stream_response(frames_fn, fps: float = 25.0) -> Response:
    """Wrap a "get current frame" callback as an MJPEG response (all pages' images use it)."""
    return Response(mjpeg_stream(frames_fn, fps),
                    mimetype="multipart/x-mixed-replace; boundary=frame")


class _StepRoutes:
    """Route registration proxy for a step: automatically prefixes endpoints with the step name.

    Flask requires globally unique endpoints, and each step module writes `@app.get("/<step>/xxx")`
    with same-named inner functions (_state / _stream / _record …), which would collide. Here
    endpoints become `<step>.<suffix>`, and step modules need not care.
    """

    def __init__(self, app, step):
        self._app = app
        self._step = step
        self._name = step.name

    def get(self, rule: str, **kwargs):
        return self._route(rule, ["GET"], kwargs)

    def post(self, rule: str, **kwargs):
        return self._route(rule, ["POST"], kwargs)

    def _route(self, rule: str, methods: list, kwargs: dict):
        prefix = f"/{self._name}/"

        def decorator(func):
            suffix = rule[len(prefix):] if rule.startswith(prefix) else rule
            endpoint = kwargs.pop("endpoint", f"{self._name}.{suffix.strip('/') or 'index'}")

            def guarded(*a, **kw):
                err = self._step.guard()
                if err:
                    return jsonify({"ok": False, "error": err}), 409
                return func(*a, **kw)

            guarded.__name__ = func.__name__
            self._app.add_url_rule(rule, endpoint=endpoint, view_func=guarded,
                                   methods=methods, **kwargs)
            return func

        return decorator


class Step:
    """A calibration step: a page + action endpoints + an artifact summary.

    Subclasses fill `name` (also URL and ownership id), `title`, `desc`, `needs`;
    implement `summary()` (what the home card shows) and `html()` (page body);
    action routes are registered in `register()` with `self.app.get/post(...)`.
    """

    name = ""
    title = ""
    desc = ""
    needs: tuple[str, ...] = ()

    def __init__(self):
        self.app = None          # route registration proxy (steps use @self.app.get(...))
        self.flask_app = None    # real Flask app
        self.rig = None
        self._steps: list = []

    # ---------- skeleton ----------

    def mount(self, app, rig, steps) -> None:
        """Mount on the app: this page + the actions registered by the subclass."""
        self.rig, self._steps, self.flask_app = rig, steps, app
        app.add_url_rule(f"/{self.name}", endpoint=f"{self.name}.page",
                         view_func=self._view, methods=["GET"])
        self.app = _StepRoutes(app, self)   # endpoints auto-prefixed with step name to avoid collisions
        self.register()

    def _view(self):
        site = getattr(self.flask_app, "site_name", "Calibration Station")
        err = self.guard()
        if err:
            body = (self.page_head()
                    + f'<div class="status err">{err}</div>'
                    + '<p><a class="brand" href="/">← back to overview</a></p>')
            return page(self.title, body, self._steps, active=self.name, site=site)
        # Opening a step page = operator wants camera/arm: claim here, the image (MJPEG stream) opens the camera.
        # If another step holds it, acquire() returns a message; ignore it — the banner shows the owner.
        self.acquire()
        return page(self.title, self.html(), self._steps, active=self.name, site=site)

    def register(self) -> None:
        """Register this step's action routes (implemented by subclasses)."""

    def guard(self) -> str | None:
        """When preconditions are unmet return a readable message: no home entry, page and API both blocked."""
        return None

    # ---------- for subclasses ----------

    def html(self) -> str:
        raise NotImplementedError

    def summary(self) -> dict:
        """Home card: {"lines": [...], "ok": bool}."""
        return {"lines": ["(this step has no artifact summary)"], "ok": False}

    def acquire(self) -> str | None:
        """Claim camera/arm; returns a message if another step holds it (caller returns it to the page)."""
        try:
            self.rig.acquire(self.name)
            return None
        except RuntimeError as e:
            return str(e)

    def page_head(self) -> str:
        """Title area of step pages (same on every page)."""
        return f"<h1>{self.title}</h1><div class='desc'>{self.desc}</div>"
