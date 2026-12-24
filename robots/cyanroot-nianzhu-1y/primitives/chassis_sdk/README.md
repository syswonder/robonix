# Slamtec Slamware chassis primitive (C++ SDK)

A [Robonix](https://github.com/syswonder/robonix) package that drives a Slamtec Slamware robot base through the vendor C++ SDK and exposes it only through standard Robonix contracts:

- chassis: `move` (bounded moves, gRPC and MCP), `odom`, `twist_in`
- `lidar`, `imu`, `health` (`state`, `stream`)
- the base's native navigation: `navigate`, `navigate/status`, `navigate/cancel`, `set_speed_limit`, `get_speed_limit`, `adjust_speed`
- the base's native map service: `pose`, `occupancy_grid`, `save_map`, `load_map`, `list_maps`, `delete_map`, `switch_mode`, `get_mode`, `get_pose`, `pose_estimate`, `reset_map`

No Driver contract is declared; Robonix supplies the shared lifecycle. The exact behavior (limits, stop rules, reply formats) is written down in [`spec/BEHAVIOR.md`](spec/BEHAVIOR.md) and checked by `tests/conformance/`.

Package-catalog navigation and mapping packages (Nav2, slam_toolbox) can also drive this base through `twist_in`, `odom`, and `lidar`; that combination is not tested here.

## Coverage

| Backend                     | System and architecture | Contracts        | Verified                                                                                                                                        |
| --------------------------- | ----------------------- | ---------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| C++ SDK 5.1.1               | Ubuntu 22.04, aarch64   | all of the above | built + fake chassis: binding compiled against SDK 5.1.1 (GCC 11); `rbnx boot` declared all 24 contracts ACTIVE; odometry about 18 Hz over 60 s |
| C++ SDK 5.1.1               | x86_64                  | all of the above | not done: no x86_64 SDK package at hand                                                                                                         |
| older C++ SDKs (4.x, 2.8.x) | any                     | none             | not done                                                                                                                                        |
| Windows, Android, iOS SDKs  | any                     | none             | not applicable: Robonix primitives run on the robot's Linux host                                                                                |

"Built" means `scripts/build.sh` compiled the binding against the SDK; "fake chassis" means the package booted under `rbnx boot` with `backend: fake` and declared every contract ACTIVE. Nothing here has been run against a real base yet.

The contract layer, the fake chassis, and all self-checks run on any machine with Python 3.10 or newer.

## Layout

| Path                    | Contents                                                                                                                                                                                                                             |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `package_manifest.yaml` | Robonix package manifest                                                                                                                                                                                                             |
| `slamware_sdk_chassis/` | contract layer (`core`, `motion`, `navigation`, `mapping`, `sensors`, `config` + `defaults.yaml`), backend interface (`backend`), SDK backend (`sdk_backend`), fake chassis and virtual clock (`fake`), Robonix binding (`provider`) |
| `native/glue.cpp`       | thin pybind11 binding over the vendor C++ SDK, built by `scripts/build.sh`                                                                                                                                                           |
| `spec/BEHAVIOR.md`      | behavior specification shared verbatim with the other Slamware chassis package                                                                                                                                                       |
| `tests/conformance/`    | conformance suite shared verbatim with the other Slamware chassis package                                                                                                                                                            |
| `tests/`                | package tests and the fixtures the conformance suite needs (`conftest.py`)                                                                                                                                                           |
| `scripts/`              | `build.sh` and `start.sh` used by `rbnx`                                                                                                                                                                                             |
| `tools/`                | self-checks run before publishing (see `tools/README.md`)                                                                                                                                                                            |

## Build and run

The vendor SDK is not included. Download the Slamware C++ SDK for your platform from Slamtec, follow its license terms, and point the build at its directory that holds `include/` and `lib/`:

```bash
SLAMWARE_SDK_DIR=<sdk>/linux-aarch64-release rbnx build -p .
rbnx start -p .          # or through a deployment manifest
```

With the SDK backend, set `sdk_host` to the base's address (and `sdk_port` if it differs from 1445). Without `SLAMWARE_SDK_DIR` the build skips the binding and only `backend: fake` works. Navigation needs a speed ceiling: the base's numeric `base.max_moving_speed` parameter, or `nav_max_linear_mps` in the configuration.

Configuration arrives with the lifecycle `init` call. Shared keys and their defaults are listed in `spec/BEHAVIOR.md` section 4; all keys, including package keys such as `backend`, `maps_dir`, topic names, and publish rates, are in `slamware_sdk_chassis/defaults.yaml`. Unknown keys are rejected.

## Safety

The speed, distance, duration, watchdog, and navigation-speed defaults are deliberately low and must be reviewed for your base before first use. You may lower them; raising them is at your own risk. Stop the base with a `move` whose fields are all zero, with `navigate/cancel`, or with the hardware emergency stop; a stop request is never rejected.

## Tests and checks

```bash
python3 -m venv .venv && .venv/bin/pip install pytest pyyaml
.venv/bin/python -m pytest -q tests
.venv/bin/python tools/catalog_check.py --capabilities-dir <robonix>/capabilities
python3 tools/leakscan.py --repo . --denylist <file outside this repository>
```

## License

Apache-2.0. The vendor SDK is not included and remains subject to its own license.
