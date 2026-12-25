# hdu-cartesian

Robonix deployment for a desktop three-axis XYZ Cartesian pen plotter. The robot writes and draws on a 180 mm × 150 mm sheet with a single pen. It has no chassis, no arm joints, no camera, and no autonomous motion: an external PLC owns interpolation, limits, and the emergency stop, while Robonix only sends validated millimetre waypoints.

![plotter](assets/robot.jpg)

## Hardware

| Component  | Model                | Deployment configuration                                                                                                                                                                             |
| ---------- | -------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Motion     | XYZ Cartesian gantry | Three linear axes; 180 mm × 150 mm travel; paper origin at the lower-left corner, +X right, +Y up                                                                                                    |
| Controller | MatrixBox MX4001 PLC | TCP server configured in `config/workcell.yaml` (example `192.168.1.50:2000`); framed `SOF 0xAA55`, `CMD`, `LEN`, `SEQ`, `PAYLOAD`, `CRC16-Modbus`; one motion command in flight, point-by-point ACK |
| Tool       | Single pen           | Pen-up / pen-down heights configured in `config/plotter.yaml` (example `z=-46` / `z=-50` mm); no pen changer, pressure control, or ink sensing                                                       |
| Compute    | Robonix host         | Linux host running the Robonix runtime (the reference setup used a Linux VM on a Windows PC)                                                                                                         |
| Paper      | 180 mm × 150 mm      | Machine zero `(0,0,0)` is 50 mm above the paper's lower-left corner in the example configuration                                                                                                     |

The PLC target and Cartesian workspace box live in `config/workcell.yaml` (template: `config/workcell.example.yaml`); the drawable area and pen heights live in `config/plotter.yaml` (template: `config/plotter.example.yaml`). Both real files are machine-local and git-ignored; copy them from the examples during setup.

Geometry is millimetres everywhere: paper coordinates, waypoints, workspace limits, and PLC payloads. The URDF is description-only and never used for control.

## Repository layout

```text
robot-hdu-cartesian/
├── robonix_manifest.yaml          # robot deployment manifest (system + primitive + skill)
├── soma.yaml                      # robot body and capability description
├── urdf/xyz_plotter.urdf          # base_link -> x/y/z sliders (description only)
├── config/
│   ├── workcell.example.yaml      # PLC target + Cartesian workspace box template
│   └── plotter.example.yaml       # drawable area + pen heights template
├── skills/
│   └── plot/                      # local plotting skill (text, scene, image, prompt, preview)
├── assets/robot.jpg               # robot preview image
├── docs/
│   └── PLC_PROTOCOL.md
├── .vlmkey.example                # VLM environment template
├── LICENSE
└── README.md
```

`config/workcell.yaml`, `config/plotter.yaml`, `.vlmkey` and `robonix_manifest.local.yaml` are local-only files covered by `.gitignore`.

## Prepare

### Prerequisites

- Robonix CLI and runtime (`rbnx setup` completed) and Python 3.10+.
- Network access for each package's `scripts/build.sh` to create its own `.venv`, install dependencies, and (for the plot skill) download the pinned font data.
- The PLC reachable from this host when you are ready to move the machine.

### Configure the robot

```bash
cp config/workcell.example.yaml config/workcell.yaml
cp config/plotter.example.yaml config/plotter.yaml
$EDITOR config/workcell.yaml   # PLC host/port/allowed_hosts and workspace box
$EDITOR config/plotter.yaml    # drawable area and pen-up/pen-down heights
```

### Configure the VLM environment

`robonix_manifest.yaml` expands `VLM_BASE_URL`, `VLM_API_KEY`, and `VLM_MODEL` from the environment. Keep the real key out of the repository:

```bash
cp .vlmkey.example .vlmkey
$EDITOR .vlmkey                # set VLM_BASE_URL / VLM_API_KEY / VLM_MODEL
source .vlmkey                 # or: set -a; . ./.vlmkey; set +a
```

> **Never commit `.vlmkey` or `robonix_manifest.local.yaml`.** `.gitignore` excludes both, but a key can still leak through shell history, logs, editor settings, or screenshots. If a key is exposed, rotate it immediately. Keep the checked-in manifest free of credentials.

## Build and boot

```bash
rbnx build -f robonix_manifest.yaml
source .vlmkey
rbnx boot -f robonix_manifest.yaml
```

In another terminal:

```bash
rbnx caps -v | grep -E 'primitive/hdu_cass_plc|skill/plot'
rbnx tools
rbnx chat
```

`rbnx build -f robonix_manifest.yaml` builds the referenced monorepo packages — the `hdu_cass_plc` primitive from `primitives/plc/hdu_cass_plc` and the local `plot` skill from `./skills/plot` — and runs each package's `scripts/build.sh`. Each package owns its `pyproject.toml` and creates a package-local `.venv` during build; there is no shared Python environment in this deployment repo. Re-run the build after changing a package or its capabilities. With a local `robonix_manifest.local.yaml`, use `-f robonix_manifest.local.yaml` with the `build`, `boot`, and `shutdown` commands below.

Stop the stack with:

```bash
rbnx shutdown -f robonix_manifest.yaml
```

Unit tests live with each package (see their READMEs): `skills/plot/tests/` for the local plot skill and `primitives/plc/hdu_cass_plc/tests/` in the monorepo. The plot skill tests need `scripts/build.sh` to have generated the font tables first; run them with pytest inside the package.

Operator endpoints from `robonix_manifest.yaml`:

| Service  | Listen address    |
| -------- | ----------------- |
| Atlas    | `0.0.0.0:50051`   |
| Executor | `0.0.0.0:50061`   |
| Pilot    | `127.0.0.1:50071` |
| Liaison  | `0.0.0.0:50081`   |

Locally, connect to `127.0.0.1`; a remote `robonix-client` can connect to this host's LAN address, so keep the host on a trusted network (or change the Atlas, Executor, and Liaison listen addresses to `127.0.0.1` for local-only use).

Example requests:

- `Write "Hello World" starting at x=10 mm, y=120 mm`
- `Home first, then write two lines: "XYZ" on the first line and "2026" on the second`
- `Draw a circle, a rectangle, and a diagonal line on a 180x150 mm canvas`
- `Draw a sitting cat on the paper in lineart mode`
- `Preview the scene as a PNG before drawing it`

## Safety and bring-up order

The PLC has no `STOP` command. Once a move is sent, Robonix cannot abort it; use the PLC-side emergency stop. A failed job leaves the pen where it stopped, and a power loss discards the absolute position.

Verify `z_down` by hand before the first run: too low punctures the paper, too high draws nothing.

Bring-up order:

0. `rbnx caps -v` must list `robonix/primitive/hdu_cass_plc/{get_state,move,home}` and `robonix/skill/plot/*`; `config/workcell.yaml` and `config/plotter.yaml` must exist with the right PLC target, drawable area, and pen heights.
1. Confirm the PLC is reachable, call `get_state` (check `plc_status`), then `power_on` and `home` via the primitive's MCP tools.
2. Confirm `get_state` reports `powered` / `homed` after the bring-up steps.
3. Dry-run a short text or scene and check the point count and bounding box.
4. Draw a small test pattern in a clear workspace area.
5. Only then run larger jobs.

If the link is lost mid-session the primitive marks the target poisoned (`transport_error=1`) and refuses further calls: `rbnx shutdown`, power-cycle the PLC, then `rbnx boot`.

## Drawing policy

The Pilot/LLM calls `robonix/skill/plot/config` before planning a drawing request. The returned flags (`debug`, `imagegen_ready`, `home_before_draw`, `preview_name`) select one of two paths:

| Request                                          | Path                                                                 |
| ------------------------------------------------ | -------------------------------------------------------------------- |
| Structured/geometric (shapes, coordinates, JSON) | `home` → `render_preview` (only when `debug=true`) → `scene`         |
| Free-form/illustrative and `imagegen_ready=true` | `home` → `prompt`; on failure, author a simple scene and use `scene` |

The skill enforces the same behavior even if the planner omits a step: `scene`/`image`/`prompt` home before the move sequence when `home_before_draw: true`, and a non-dry-run `scene` writes `output_dir/last_preview.png` before moving when `debug: true`. Passing `skip_home=true` / `skip_preview=true` prevents duplicate work after the planner has already performed that step. Preview failures are warnings and never block drawing.

## Robot description

`soma.yaml` and `urdf/xyz_plotter.urdf` are served by Soma. The description contains the body footprint, the three-axis tree, and the complete capability boundary used by Pilot and other consumers. See `skills/plot/README.md` for the skill's layering and data flow, and `docs/PLC_PROTOCOL.md` for the wire protocol.

The robot cannot move its base, navigate, sense the environment, avoid obstacles, change pens or colours, control pen pressure, or verify drawing quality. Text is limited to ASCII letters/digits and the 3755 GB2312 level-1 hanzi in the vendored single-stroke font; punctuation is not supported.

## License

MIT.
