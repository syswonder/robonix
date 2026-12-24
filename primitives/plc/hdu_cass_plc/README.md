# hdu_cass_plc_rbnx

A general-purpose communication primitive for the HDU (Hangzhou Dianzi University) CASS PLC development platform.

## Capability surface

| Contract                                   | Mode  | Transport | Source / handler                                       |
| ------------------------------------------ | ----- | --------- | ------------------------------------------------------ |
| `robonix/primitive/hdu_cass_plc/get_state` | `rpc` | gRPC, MCP | `hdu_cass_plc/main.py` — `get_state` / `get_state_mcp` |
| `robonix/primitive/hdu_cass_plc/move`      | `rpc` | gRPC, MCP | `hdu_cass_plc/main.py` — `move` / `move_mcp`           |
| `robonix/primitive/hdu_cass_plc/home`      | `rpc` | gRPC, MCP | `hdu_cass_plc/main.py` — `home` / `home_mcp`           |
| `robonix/primitive/hdu_cass_plc/power_on`  | `rpc` | MCP       | `hdu_cass_plc/main.py` — `power_on_mcp`                |
| `robonix/primitive/hdu_cass_plc/power_off` | `rpc` | MCP       | `hdu_cass_plc/main.py` — `power_off_mcp`               |

Request and extra response fields per contract:

- `get_state`: request `coord_system`; extra response fields `position[]`, `busy`, `valid`, `powered`, `homed`
- `move`: request `coord_system`, `position`; extra response fields `elapsed_s`, `limit_detail`
- `home`: no request fields; extra response fields `busy`, `elapsed_s`
- `power_on` / `power_off`: no request fields; no extra response fields

## Supported coordinate systems

- `coord_system=0` is ACS (joint angles in degrees, count = manifest `config.dof`).
- `coord_system=1` is MCS (x,y,z in mm + rx,ry,rz in degrees, base frame, Euler XYZ, `R = Rz·Ry·Rx`).
- `move.position` is variable-length: ACS has exactly `dof` entries; MCS has 6 (if only the first 3 are given, orientation is zero-padded).

The on-wire payload is always 6-dimensional (the PLC firmware parses both ACS and MCS as 6 int32 values); targets are zero-padded to 6 before transmission. `get_state` truncates in the opposite direction: ACS returns `dof` values, MCS returns 6.

## Driver-init lifecycle

- INIT: parses `workcell.yaml`, builds the connection pool, and validates transport tuning — without opening any connection. The first request opens the session, so starting while the cabinet is still off costs only one failed request (plus a `connect_backoff_s` cooldown), not an INIT failure.

- Single session: the PLC serves one connection at a time. Requests to the same `host:port` are serialized within the process; callers that cannot acquire the lock within `queue_timeout_s` get `transport_error=5` (busy).

- No automatic reconnect after channel failure. If a frame has been sent and the channel then fails (connect / send / ACK timeout / malformed response, i.e. `transport_error` 1–4), that target is marked *poisoned*. Subsequent requests fail fast with `transport_error=1`; recovery is to power-cycle the PLC and restart the service.

  - Failure to merely *establish* a session is different: it only starts the `connect_backoff_s` cooldown, and the next request tries again after the cooldown.
  - The only in-session retry is `reconnect_grace_s`: if a freshly established connection does not answer PING, wait that long and retry once (the PLC needs about 8 s before it accepts connections again).

- SHUTDOWN: closes each session with the `0x0A` → ACK → FIN handshake. Closing the socket bare (SIGKILL, unplugging the network cable) leaves the PLC stuck on the old session — TCP connects but frames are never answered, and only a power cycle recovers it. Normal `rbnx shutdown` is the only safe way to stop.

- SHUTDOWN first disables the servos (`shutdown_power_off`, default `true`): every target this process actually connected to receives one `POWER_OFF` before the session is closed, so a stopped stack does not leave an enabled axis group behind. It uses only existing, healthy sessions — never opens a new connection just to power off, since that would hang on a cabinet that is powered off or stuck on an old session. This is not an emergency stop and does not abort in-flight motion; a disabled vertical axis may still drop. Each target waits up to `power_timeout_s`; failures are only logged and shutdown continues, because the `0x0A` close still has to happen. If the site requires stopping the stack without changing the enable state, set `shutdown_power_off: false`.

## Layout

```text
primitive-hdu-cass-plc/
├── package_manifest.yaml      # build / start / stop hooks, five contracts
├── pyproject.toml             # dependency declarations for the package .venv
├── config/workcell.example.yaml # deployment config template (actual workcell.yaml is git-ignored)
├── capabilities/              # five *.v1.toml + srv/*.srv (inputs to rbnx codegen)
├── scripts/                   # build.sh / start.sh / stop.sh (manifest hooks, executable)
├── tests/                     # stdlib unittest, no robonix runtime needed, no PLC connection
├── CAPABILITY.md / config.spec / README.md / LICENSE / .gitignore
└── hdu_cass_plc/
    ├── main.py            # handlers, gRPC + MCP registration, INIT / SHUTDOWN
    ├── conventions.py     # ACS/MCS, units, variable-length position validation
    ├── safety.py          # Cartesian workspace check (MCS targets only)
    ├── settings.py        # workcell.yaml parser + path resolution + TcpTarget
    ├── plc.py             # bridge: sdk Result -> contract fields, error codes
    ├── link.py            # connection pool: serialization, whitelist, cooldown, poisoning
    └── plc_sdk/           # AA55 frames and TCP client (read-only component)
```

## Config (passed via Driver(CMD_INIT, config_json))

See [config.spec](config.spec) for details:

| Key                  | Default                | Meaning                                                                                  |
| -------------------- | ---------------------- | ---------------------------------------------------------------------------------------- |
| `dof`                | required               | Number of joints (1..6); determines ACS length and `get_state` output count              |
| `supports_mcs`       | `true`                 | When `false`, MCS requests return `transport_error=7`                                    |
| `reject_zero_target` | `true`                 | Rejects all-zero `move` targets                                                          |
| `shutdown_power_off` | `true`                 | Sends `POWER_OFF` to connected targets before shutdown (disables, not an emergency stop) |
| `workcell_file`      | `config/workcell.yaml` | Location of the site configuration                                                       |
| Transport tuning     | see spec               | `*_timeout_s`, `max_queue_depth`, cooldown, speed estimates                              |

## Build

```bash
rbnx validate .
rbnx build -p .            # or rbnx build -p /path/to/primitive-hdu-cass-plc
```

## Test

```bash
bash scripts/build.sh
.venv/bin/python -m unittest discover -s tests -t tests
```

## License

Apache-2.0.
