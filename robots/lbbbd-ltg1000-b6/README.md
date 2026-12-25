# lbbbd-ltg1000_b6

Robonix deployment for a fixed-base LTG1000-B 6-DOF industrial arm.

![LTG1000-B 6-axis industrial arm](assets/robot.jpg)

## Hardware

| Component    | Content                              | Deployment configuration                                                                                       |
| ------------ | ------------------------------------ | -------------------------------------------------------------------------------------------------------------- |
| Arm          | LTG1000-B, 6 axes, fixed base        | No mobile base, no navigation; joint limits are enforced by the PLC                                            |
| Controller   | HDU / CASS control cabinet (CODESYS) | `AA55` binary TCP; default `192.168.0.104:2000`, see `config/workcell.yaml` → `tcp`                            |
| End effector | None                                 | No gripper on this machine; the MCS tool point is flange + offset                                              |
| Sensors      | None                                 | No camera, no LiDAR; no pushed joint-state stream                                                              |
| Kinematics   | FK and IK inside the PLC             | This layer performs no coordinate conversion; the workspace box for MCS targets is enforced by this deployment |
| Platform     | Python 3 + Robonix system services   | atlas, soma, vitals, executor, pilot, liaison; no ROS 2 graph                                                  |

The PLC target and the Cartesian workspace box live in `config/workcell.yaml` (template: `config/workcell.example.yaml`). The real file is machine-local and git-ignored; copy it from the template during setup.

## Repository layout

```text
robot-lbbbd-ltg1000_b6/
├── robonix_manifest.yaml          # robot deployment manifest (system + primitive)
├── soma.yaml                      # robot body and capability description
├── urdf/ltg1000_b_6.urdf          # placeholder model (description only, not used for motion control)
├── config/
│   └── workcell.example.yaml      # PLC target + Cartesian workspace box template
├── assets/robot.jpg               # robot preview image
├── scripts/
│   ├── build.sh                   # prepare .venv and build the packages in the manifest
│   └── start.sh                   # source .vlmkey and boot the stack
├── .vlmkey.example                # VLM environment template
├── LICENSE
└── README.md
```

`config/workcell.yaml`, `.vlmkey`, `robonix_manifest.local.yaml`, `rbnx-build/`, `rbnx-boot/`, and `.venv/` are local-only files covered by `.gitignore`.

## Prepare

### Prerequisites

- Network: The host must also be able to route to the control cabinet, and the cabinet address must be listed in `config/workcell.yaml` → `tcp.allowed_hosts`.
- Pilot VLM key:
  ```bash
  cp .vlmkey.example .vlmkey
  chmod 600 .vlmkey                 # then fill in the three values
  source .vlmkey                    # or: set -a; . ./.vlmkey; set +a
  ```

> **Never commit `.vlmkey` or `robonix_manifest.local.yaml`.** `.gitignore` excludes both, but a key can still leak through shell history, logs, editor settings, or screenshots. If a key is exposed, rotate it immediately. Keep the checked-in manifest free of credentials.

### Configure the robot

Site facts live in one file, `config/workcell.yaml`: who to talk to, who is allowed to drive it (`tcp`), and where the arm may go (`workspace`). It is not checked in (it contains site-private addresses); copy it from the template:

```bash
cp config/workcell.example.yaml config/workcell.yaml
$EDITOR config/workcell.yaml   # narrow tcp.allowed_hosts and workspace for the site
```

```yaml
tcp:
  host: 192.168.0.104
  port: 2000
  allowed_hosts: [192.168.0.104]

workspace:
  enabled: true
  x: [-1270.0, 1270.0]      # mm, base frame
  y: [-1270.0, 1270.0]
  z: [-200.0, 1270.0]       # below the work surface means a collision
  rx: null                  # null = unlimited
  ry: null
  rz: null
```

- `tcp` — default target and allowlist. Requests that leave `target_host` / `target_port` empty go here. The allowlist matches exactly (IP or hostname), with no CIDR support; the default target is automatically added. Missing `host` / `port` / `allowed_hosts` makes INIT fail — it never degrades to "any machine" or "anyone may drive it".
- `workspace` — Cartesian box in the base frame, closed interval (`min <= v <= max`). Only MCS targets are checked, before any frame is sent; ACS targets are handed to the PLC's joint limits. The template's x/y values are the reachable envelope, not a workcell: narrow them for the site. `z=-200` is the lower bound below the work surface — do not lower it just to make a test pass.
- Parser — deliberately a tiny YAML subset (sections + indented keys; the file itself is still valid YAML). Unknown sections or keys, duplicate keys, missing required keys, wrong types, or an inverted range all make INIT fail and report the line number. A missing or unreadable file also makes INIT fail. `workspace.enabled: false` is allowed but logs a warning: `move` then stops blocking any MCS target.
- Read once at INIT — restart the stack after editing.
- Path resolution — absolute path → deployment root (first directory upward from the package root containing `robonix_manifest*.yaml`) → `$RBNX_INVOCATION_CWD` (observed to be the package directory; not reliable on its own) → current directory → package root. The deployment root is the normal location for `path:` and cached (`url:`) packages.

Manifest `config:` keys:

| Key                  | Default                | Meaning                                                                                                        |
| -------------------- | ---------------------- | -------------------------------------------------------------------------------------------------------------- |
| `dof`                | required               | Joint count (1..6); determines ACS length and `get_state` output count; joint names `J1..J<dof>` are generated |
| `supports_mcs`       | `true`                 | When `false`, MCS requests return `transport_error=7`                                                          |
| `reject_zero_target` | `true`                 | Reject an all-zero `move` target                                                                               |
| `workcell_file`      | `config/workcell.yaml` | Location of the site-facts file                                                                                |
| Transport tuning     | see spec               | Timeouts, queue depth, cooldown, speed estimation                                                              |

Transport keys outside the known table make INIT fail. `allowed_hosts` / `default_port` in the manifest are ignored with a warning — the allowlist and port are defined only in `workcell.yaml`.

## Build and boot

```bash
# Standard entry: prepare .venv and build the packages declared in the manifest
bash scripts/build.sh
bash scripts/start.sh
```

`build.sh` is the standard entry. It prepares the deployment venv, points `RBNX_CODEGEN_PYTHON` and `PATH` at it, and builds every package declared in the manifest (`--no-update-check` skips the pre-build update check — on the first build the primitive is cloned into `rbnx-boot/cache/` if it is not there yet). The primitive's `scripts/build.sh` runs:

```bash
rbnx codegen -p "$PKG" --mcp
```

and then an AST syntax-only check over `hdu_cass_plc/` (including `plc_sdk`). `--mcp` is mandatory: handler parameter/return annotations use the generated `hdu_cass_plc_mcp` module, so a build without it fails at import time rather than on the first MCP call.

To rebuild only the primitive (after the first build it sits in the cached checkout in `rbnx-boot/cache/`):

```bash
rbnx build -p rbnx-boot/cache/<primitive checkout>
```

Run a build once before the first boot — `rbnx boot`'s inline build fallback does not set `RBNX_CODEGEN_PYTHON` the same way.

Bare entry — export the three VLM variables, then put `.venv/bin` first on `PATH`:

```bash
export VLM_BASE_URL=... VLM_API_KEY=... VLM_MODEL=...
export PATH="$PWD/.venv/bin:$PATH"
rbnx boot -f ./robonix_manifest.yaml
```

`.venv/bin` matters at runtime too, not just at build time: when loading the primitive, `robonix-api` imports `mcp` / `fastmcp`, which are installed in the venv. `scripts/start.sh` sets PATH; a bare `rbnx boot` does not. Both `start.sh` and `build.sh` prefer a local `robonix_manifest.local.yaml` (if present) and otherwise use `robonix_manifest.yaml`.

After boot:

```bash
rbnx caps     # hdu_cass_plc [ACTIVE]
rbnx tools    # get_state / move / home / power_on / power_off
rbnx ask "..." # or rbnx chat
```

Stop the stack:

```bash
rbnx shutdown -f robonix_manifest.yaml
```

Unit tests live in the primitive repository (see its README); this deployment repository has no Python unit tests of its own.

Operator endpoints from `robonix_manifest.yaml`:

| Service  | Listen address    |
| -------- | ----------------- |
| Atlas    | `127.0.0.1:50051` |
| Executor | `127.0.0.1:50061` |
| Pilot    | `127.0.0.1:50071` |
| Liaison  | `0.0.0.0:50081`   |
| Soma     | `127.0.0.1:50091` |
| Vitals   | `127.0.0.1:50093` |

All but Liaison listen on loopback only; Liaison binds `0.0.0.0`, so keep the host on a trusted network, or change it back to `127.0.0.1` if needed.

## Contracts and model entry

All five are `mode: rpc` — MCP is a transport, not a mode, so the `.toml` files are transport-agnostic.

| Contract    | gRPC | MCP | Request                                                     | Extra response fields                             |
| ----------- | :--: | :-: | ----------------------------------------------------------- | ------------------------------------------------- |
| `get_state` |  ✅  | ✅  | `coord_system`                                              | `position[]`, `busy`, `valid`, `powered`, `homed` |
| `move`      |  ✅  | ✅  | `coord_system`, `position` (ACS: `dof` values; MCS: 3 or 6) | `elapsed_s`, `limit_detail`                       |
| `home`      |  ✅  | ✅  | —                                                           | `busy`, `elapsed_s`                               |
| `power_on`  |  —   | ✅  | —                                                           | —                                                 |
| `power_off` |  —   | ✅  | —                                                           | —                                                 |

Common response fields are `transport_ok` / `transport_error` / `plc_status` / `plc_err`; whenever `transport_ok` is false, `plc_status` is `-1`. Every request also carries optional `target_host` / `target_port` — when empty, the `tcp` target from `workcell.yaml` is used.

- `coord_system=0` (ACS) — six joint angles in degrees, in the order of `joint_names` and the PLC's axis order. Do not reorder by mechanical intuition.
- `coord_system=1` (MCS) — x,y,z in mm plus rx,ry,rz in degrees, base frame, Euler XYZ (`R = Rz·Ry·Rx`).
- `position` is variable-length — ACS must be exactly 6. MCS accepts 3 (translation only; orientation padded with zeros) or 6 (translation + orientation). Any other length returns `transport_error=7` without sending a frame.
- No unit conversion — a wrong unit does not error; it just goes somewhere else.
- `move` / `home` block until ACK — the PLC replies only after motion completes, so returning means the axis group has arrived.
- `power_on` does not return immediately — it waits for the PLC's internal `powerDone` (up to 20 s; `power_timeout_s: 25.0`). The brake releases here, so a vertical axis can sag.
- `get_state` is read-only and callable at any time. `plc_status=4` before `power_on` is the device saying "not enabled"; the link is fine.
- `powered` / `homed` are inferred values derived from this process's command history, not states reported by the PLC. They reset on restart, link loss, or when the PLC returns `status=4`.

Robonix accesses the model through pilot (VLM) → RTDL → executor → MCP, not an external MCP client. The pilot catalog lists only capabilities on the MCP transport, and MCP tool names are the last segment of the contract ID (`get_state`, `move`, `home`, `power_on`, `power_off`) — derived by the framework, not configurable. Because `power_on` / `power_off` are MCP-only, gRPC clients cannot find a provider for them.

This deployment has no task-level skills: the five tools above are the entire interface visible to the model. There is also no confirmation step — the model emits an action node and it is executed. Software-side protection is limited to the primitive's per-command validation plus a narrow `workspace` box; the emergency stop must be hard-wired.

## Safety and bring-up order

There is no `stop`, no speed field, and no pushed joint-state stream — none of them exist in the protocol. The emergency stop must be a separate hard circuit. This primitive has no `motion_enabled` master switch: after INIT succeeds, all contracts are available. What actually protects the machine is the validation before each command sends a frame:

- Workspace box — `move` rejects MCS targets outside the Cartesian box in `workcell.yaml` (`workspace`) with `transport_error=12`, `plc_status=-1`, `elapsed_s=0`, and writes the offending axes into `limit_detail`. ACS targets pass through as-is and are judged by the PLC's own joint limits: this layer does not do kinematics and does not keep a second copy of DH parameters that could drift from the real machine. A 3-component MCS target only checks the three axes the caller actually specified.
- Zero target — an all-zero target is rejected by default (`reject_zero_target`); an empty request built by an agent is naturally all-zero, and letting it through would send the arm back to zero. Use `home` to return to zero.
- Allowlist — a target not in `tcp.allowed_hosts` is rejected before the SYN is sent (`transport_error=6`). Exact match only, no CIDR; `[]` / `null` means unrestricted and must be written explicitly.
- Parameter checks — a bad `coord_system`, a wrong `position` length, NaN, and `supports_mcs: false` all return `transport_error=7` without sending a frame.
- Readiness — `powered` / `homed` are inferred; judge by `valid` + `plc_status`, not by `powered` alone.

Bring-up order:

0. `rbnx caps` must list `hdu_cass_plc [ACTIVE]`; `config/workcell.yaml` must exist with `tcp` / `workspace` narrowed for the site.
1. Confirm the control cabinet is reachable and call `get_state` read-only, checking `plc_status`: `plc_status=4` means "not enabled" with a healthy link. Do not send any motion command before the read-only check passes.
2. Follow the order the PLC requires: `power_on` (MCP) → `home` → `move`.

INIT does not connect — it only parses `workcell.yaml` and creates the connection pool. Booting while the cabinet is still off costs only one failed request (plus cooldown), not an INIT failure. There is no `motion_enabled` switch to flip: "read-only first" is a procedure requirement, not enforced by a master switch.

`transport_error` — the link-side codes:

| Code | Meaning                           | Where to look                                                |
| ---- | --------------------------------- | ------------------------------------------------------------ |
| 0    | None                              | —                                                            |
| 1    | Connect failed / channel dead     | Arm powered off, IP/port, allowlist, PLC needs a power cycle |
| 2    | Send failed                       | Connection closed by peer                                    |
| 3    | ACK timeout                       | Motion longer than estimated, or PLC stuck                   |
| 4    | Malformed response                | Firmware / protocol version mismatch                         |
| 5    | Queue timeout (busy)              | Too many concurrent commands to the same arm                 |
| 6    | Target not in allowlist           | `workcell.yaml` → `tcp.allowed_hosts`                        |
| 7    | Invalid parameter (no frame sent) | Length, coordinate system, NaN, zero target                  |
| 11   | Primitive not initialized         | `on_init` failed                                             |
| 12   | Outside workspace (no frame sent) | `workcell.yaml` → `workspace`; see `limit_detail`            |

8 / 9 / 10 are retired (used by the former gRPC upstream provider); values are not reused so old logs are not misread.

`plc_status` — the PLC's own answer:

| Code | Meaning                 | Trigger                                                                |
| ---- | ----------------------- | ---------------------------------------------------------------------- |
| 0    | OK                      | Command completed                                                      |
| 1    | Invalid parameter       | `LEN<2`, `TYPE/SYSTEM > 1`, `TYPE` does not match firmware `CoordType` |
| 2    | Motion error            | `plc_err` is the motion block's `ErrorID`                              |
| 3    | Unknown command         | `CASE` falls through to `ELSE`                                         |
| 4    | Not enabled / not ready | `NOT powerDone` or `NOT RAP_Valid`; `READ_POS` also returns 4          |
| 5    | PLC internal timeout    | 20 s waiting for power-on, 120 s waiting for motion                    |

When `transport_ok=false`, `plc_status` is always `-1` (the PLC never spoke). So `plc_status=2` means "link fine, device refused"; `plc_status=4` usually just means "not powered on yet". In the field, `plc_status=2` has been observed with `plc_err` 38 (over limit), 10 (unreachable), and 151 (ignored by firmware); other values are only accumulated through use.

### Emergency stop, disconnects, and recovery

- AA55 has no STOP command and no software abort. `power_off` is servo disable, not an emergency stop: a disabled vertical axis will drop. A real emergency stop must be an independent hard circuit.
- Single session — the PLC serves one connection at a time. Requests to the same `host:port` queue and serialize inside the process; callers that fail to get the lock (beyond `queue_timeout_s`) return `transport_error=5`.
- No automatic reconnect after channel failure — if a frame was already sent and the channel then fails (`transport_error` 1–4), that target is marked *poisoned*; subsequent requests fail fast with `transport_error=1`. Recovery is to power-cycle the PLC and restart the service. A mere *connect* failure only starts a `connect_backoff_s` (5 s) cooldown. If a freshly established connection does not answer PING, it is retried once after `reconnect_grace_s` (8 s).
- Shutdown is a handshake — `0x0A` → ACK → wait for the PLC's FIN. A bare socket close (`kill -9`, pulled cable, client crash) leaves the PLC stuck on the old session: TCP connects, but frames are never answered, and only a power cycle fixes it. Close the stack normally (`Ctrl-C` / `rbnx shutdown`); wait about 8 s after a normal close before reconnecting, because the PLC needs that time to return to the `Accept` state.
- Shutdown also disables the servos (primitive config `shutdown_power_off: true`, on by default). For every target this process actually holds a link to, it sends one `POWER_OFF` before closing the session, so stopping the stack does not leave an enabled arm behind. It sends no frames to targets never connected to, nor to poisoned channels — those would just hang on the handshake timeout. This is not an emergency stop and does not abort motion in flight; a disabled vertical axis can sag just as with a manual `power_off`. Each target waits up to `power_timeout_s` (25 s); failures are only logged and the shutdown proceeds. Set `false` only if the site requires "stopping the stack does not change the enable state".
- Idle timeout stays 0 — every disconnect needs a handshake, and the PLC is single-session, so the connection stays up for the life of the process.
- After an emergency-stop reset — clear the fault on the cabinet / teach pendant first, boot, and call `get_state` read-only: `plc_status=4` means "not enabled" with a healthy link. Then follow the order the PLC requires: `power_on` (MCP) → `home` → `move`. Do not send motion commands before the read-only check passes.
- If the link is lost mid-session, the primitive marks the target poisoned (`transport_error=1`) and refuses further calls: `rbnx shutdown`, power-cycle the control cabinet, then `rbnx boot`.

## Robot description

`urdf/ltg1000_b_6.urdf` is a placeholder model, not a measured model: its link/joint chain, DH parameters, masses, and limits were reconstructed from PLC-side constants and a few probing points, not from vendor CAD or calibration. It is for Soma (`urdf.path` in `soma.yaml`); it only needs to be readable and to display a plausible six-axis chain in RViz.

The runtime motion path never reads it: `get_state` / `move` go through ACS/MCS, and FK and IK are inside the PLC. Until a real URDF arrives, do not use this file for collision checks, TF queries, or grasp planning. When replacing it, re-check `components[].urdf_link` / `urdf_joint` in `soma.yaml` — Soma does no cross-validation, and a stale name only shows up later as a missing TF frame.

`soma.yaml` and the URDF are served by Soma and describe the body and its kinematic chain; they also declare the complete capability boundary used by Pilot and other consumers. The robot cannot move its base, navigate, sense the environment, or avoid obstacles; cannot grasp (no gripper); cannot abort a motion already sent; cannot set speed; and cannot report a true enable / homed state.

## License

Apache-2.0. See [LICENSE](LICENSE).
