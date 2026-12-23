# primitive-xmos-xvf3800-doa-rbnx

Robonix primitive package `robonix.primitive.xmos.xvf3800.doa`: reads the speaker direction (direction of arrival, DoA) and voice energy from an **XMOS XVF3800** microphone array and answers one request with the latest snapshot.

- **Read-only.** The provider only ever runs `xvf_host <NAME>` for two read parameters. It never sends a value, so it never writes a chip parameter (XVF3800 parameters are persisted in flash). See [Read-only gate](#read-only-gate).
- **No audio.** Capturing or playing audio is the job of a standard audio primitive; this package does not open the microphone stream.

## Dependencies and installation

| Item                                              | Where it comes from                                                                                                                                      |
| ------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Python ≥ 3.10, [`uv`](https://docs.astral.sh/uv/) | host                                                                                                                                                     |
| Robonix CLI `rbnx` and Atlas                      | [Robonix](https://github.com/syswonder/robonix)                                                                                                          |
| `robonix-api` 0.1.x                               | installed into the package venv by `scripts/build.sh` from the Robonix installation that boots it (`rbnx path robonix-api`), so client and runtime match |
| XMOS host tool `xvf_host`                         | **not bundled.** Obtain it from XMOS with the XVF3800 host-control tools under XMOS's licence, then set `xvf_host_path`                                  |

```bash
bash scripts/build.sh   # venv under rbnx-build/, robonix-api, then `rbnx codegen`
bash scripts/start.sh   # runs `python -m xvf3800_doa.service`
```

Dependencies go into `rbnx-build/venv` only. Under Robonix, `rbnx` runs the manifest's `build:` and `start:`; configuration arrives through the Driver INIT command.

Run the tests (no device, no Robonix needed):

```bash
uv venv .venv && uv pip install --python .venv/bin/python pytest
.venv/bin/python -m pytest -q
```

## Contract

| Contract                                      | Mode | IDL                                                 | Request | Response                                  |
| --------------------------------------------- | ---- | --------------------------------------------------- | ------- | ----------------------------------------- |
| `robonix/primitive/xvf3800_doa/get_direction` | rpc  | `capabilities/lib/xvf3800_doa/srv/GetDirection.srv` | empty   | `bool ok`, `string detail`, `string json` |

Robonix has no standard sound-direction contract, so the package defines its own under `capabilities/`. Lifecycle uses the shared `robonix/lifecycle/driver` and is not declared in the manifest.

- `ok` is true when a reading exists and the source is readable now.
- `detail` is `""` when `ok`; otherwise the `unavailable` reason or `no reading yet`.
- `json` is the snapshot object below. The request never waits for the chip: a background thread reads it and the RPC returns the newest data.

### Response fields (`json`)

Missing values are `null`. Angles are degrees.

| Field             | Type           | Meaning                                                                                                                                                     |
| ----------------- | -------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `bearing_deg`     | number \| null | `wrap180(azimuth_sign × (azimuth_raw_deg − zero_offset_deg))`; left positive (REP-103); range (−180, 180\]. `null` when the chip reports no direction (NaN) |
| `azimuth_raw_deg` | number \| null | chip azimuth (first value of `AUDIO_MGR_SELECTED_AZIMUTHS`, radians on the wire) in \[0, 360)                                                               |
| `calibrated`      | bool           | `zero_offset_deg` was configured (0 counts as configured)                                                                                                   |
| `voice`           | bool \| null   | azimuth is not NaN **and** any beam energy > 0                                                                                                              |
| `energy`          | number \| null | largest of the beam energies from `AEC_SPENERGY_VALUES`; `null` if that read failed                                                                         |
| `spread_deg`      | number \| null | circular standard deviation, √(−2 ln R), of `bearing_deg` over voiced beats in the last `spread_window_s`; `null` below 2 beats                             |
| `median_deg`      | number \| null | circular median of `bearing_deg` over voiced beats in the last `median_window_s`: the sample with the smallest summed arc to the others                     |
| `t_ms`            | int \| null    | wall-clock time of the latest beat, ms since the Unix epoch                                                                                                 |
| `age_ms`          | int \| null    | how old the latest beat is when the request is answered                                                                                                     |
| `beats_ok`        | int            | beats kept since the provider started                                                                                                                       |
| `read_failures`   | int            | beats voided because the direction read failed                                                                                                              |
| `unavailable`     | string \| null | why the source cannot be read now: the tool is missing, or the latest direction read failed. Cleared by the next good beat                                  |

**Compatibility:** fields are only ever appended, never renamed or removed. Readers must ignore fields they do not know.

## How a beat works

Every `beat_s` the reader reads the direction, then the energy:

1. Direction read fails → the whole beat is voided, `read_failures` + 1, energy is not read.
2. Energy read fails → the beat is kept with `energy = null`, `voice = false`.
3. The tool is missing → nothing is launched; it is looked for again every second and reading resumes by itself when it is back.

About 5 s of beats are kept for the windowed statistics.

## Configuration

Keys arrive in the Driver INIT config. Unknown keys are ignored; a bad value fails INIT with a message naming the key.

| Key                | Default    | Allowed                                               | Meaning                                                                |
| ------------------ | ---------- | ----------------------------------------------------- | ---------------------------------------------------------------------- |
| `xvf_host_path`    | `xvf_host` | non-empty                                             | path or `PATH` name of the XMOS host tool                              |
| `beat_s`           | 0.15       | 0.05 – 2.0 s                                          | time between beats                                                     |
| `zero_offset_deg`  | unset      | finite                                                | chip azimuth that should read as straight ahead; sets `calibrated`     |
| `azimuth_sign`     | 1          | 1 or −1                                               | use −1 if the board's azimuth grows clockwise seen from above          |
| `spread_window_s`  | 0.5        | 0.05 – 5.0 s                                          | window for `spread_deg`                                                |
| `median_window_s`  | 2.0        | 0.05 – 5.0 s                                          | window for `median_deg`                                                |
| `source`           | `xvf_host` | `xvf_host`, `fake_fixed`, `fake_sweep`, `fake_silent` | where readings come from                                               |
| `fake_azimuth_deg` | 90.0       | finite                                                | fake talker angle (`fake_fixed`) or start angle (`fake_sweep`, 45 °/s) |

Fixed internal constants (in `xvf3800_doa/config.py`): history kept 5 s, missing-tool recheck 1 s, one host-tool read times out after 1 s.

## Read-only gate

`xvf3800_doa/read_gate.py` is the only module that starts a process. It accepts exactly `[tool, NAME]` with `NAME` in its whitelist (`AUDIO_MGR_SELECTED_AZIMUTHS`, `AEC_SPENERGY_VALUES`); any extra argument, other name, or changed spelling raises `GateError` before anything runs. `tests/test_read_gate.py` pins this, including a scan that no other module launches processes. The fake sources pass through the same gate.

The parser expects the tool to print `NAME v1 v2 ...` (with `nan` allowed).

## Coverage

| Behaviour                                                    | Fake source (tests)      | aarch64 · Humble VM                                                                           | Real XVF3800             |
| ------------------------------------------------------------ | ------------------------ | --------------------------------------------------------------------------------------------- | ------------------------ |
| Direction and energy read, field values                      | fake-tested              | built + fake-backend boot: `fake_fixed` at 30° answered with every field                      | not verified on hardware |
| Host-tool output format `NAME v1 v2 ...`                     | fake-tested (stub tool)  | unit tests (Python 3.10)                                                                      | not verified on hardware |
| Read-only gate (other names and values refused)              | fake-tested              | unit tests (Python 3.10)                                                                      | not verified on hardware |
| Half-beat failure (direction / energy)                       | fake-tested              | unit tests (Python 3.10)                                                                      | not verified on hardware |
| Angle normalisation, circular spread and median across ±180° | fake-tested              | unit tests (Python 3.10)                                                                      | not verified on hardware |
| `azimuth_sign` default matches the board's rotation          | not applicable           | not applicable                                                                                | not verified on hardware |
| Tool missing, recheck each second, recovery                  | fake-tested              | built + fake-backend boot: missing tool path keeps the provider ACTIVE and sets `unavailable` | not verified on hardware |
| Robonix registration and `get_direction` RPC                 | response building tested | built + fake-backend boot: `get_direction` ACTIVE, one call answered                          | not verified on hardware |

VM run 2026-11-17 (aarch64, Ubuntu 22.04, ROS 2 Humble, Python 3.10; fake source only, no device). Logs on the bench VM under `~/opensrc-m2/xvf3800-doa-deploy/`: `build.log`, `pytest-py310.out`, `fake/rbnx-boot/logs/`, `missing/rbnx-boot/logs/`, and `*/call.out` for the raw responses.

## License

Apache-2.0.
