# primitive-nvidia-jetson-health-rbnx

Robonix primitive package `robonix.primitive.nvidia.jetson.health`: whole-board health for NVIDIA Jetson modules, served through the **standard** Robonix health contracts. It reports SoC thermal zones and, where the board has one, the INA3221 power monitor rails.

The provider is strictly read-only: it only reads files under sysfs. It never writes to sysfs, never calls `nvpmodel` or `jetson_clocks`, and never starts external processes.

## Contracts

| Contract                          | Mode              | IDL                                | What you get                                                             |
| --------------------------------- | ----------------- | ---------------------------------- | ------------------------------------------------------------------------ |
| `robonix/primitive/health/state`  | rpc               | `health/srv/GetHealthState.srv`    | One `HealthState` snapshot                                               |
| `robonix/primitive/health/stream` | rpc_server_stream | `health/srv/StreamHealthState.srv` | One `HealthState` frame every `stream_period_s` until the caller cancels |

Both contracts ship with Robonix (`capabilities/primitive/health/`); this package declares no contracts of its own. Lifecycle uses the shared Robonix driver contract, so no `driver` entry appears in the manifest.

### Field mapping

`HealthState`

| Field         | Value                                                                                               |
| ------------- | --------------------------------------------------------------------------------------------------- |
| `voltage`     | Bus voltage (V) of the rail named by `input_rail` (default `VDD_IN`); `-1` when that rail is absent |
| `charging`    | Always `false` (Jetson has no battery)                                                              |
| `remaining_s` | Always `-1`                                                                                         |
| `readings`    | Thermal readings first (zone order), then power rails                                               |

`SensorReading` (any field that does not apply or cannot be read is `-1`)

| Source                 | `name`                          | `temp_c` | `voltage` | `current_a` | `battery_percent` |
| ---------------------- | ------------------------------- | -------- | --------- | ----------- | ----------------- |
| Thermal zone           | zone `type`, e.g. `cpu-thermal` | °C       | -1        | -1          | -1                |
| INA3221 rail           | rail label, e.g. `VDD_IN`       | -1       | V         | A           | -1                |
| No usable thermal zone | `thermal_unavailable`           | -1       | -1        | -1          | -1                |

### Sources and rules

- **Thermal zones**: `/sys/class/thermal/thermal_zone*/{type,temp}`, `temp` in millidegrees Celsius. Only `thermal_zone*` entries are read; `cooling_device*` entries are ignored. A zone is reported when its lower-cased `type` starts with one of `thermal_prefixes` (default `cpu, gpu, soc, tj`; `tj` is the junction temperature, the maximum over the on-die sensors). Zones are ordered by zone number; a repeated `type` is suffixed `@thermal_zone<N>`.
- **Unavailable values are not faults**: a temperature outside `[temp_min_c, temp_max_c]` (default -40..150 °C) or an unreadable `temp` file is reported as `temp_c = -1`. For example, Orin reports -256 °C for the `cv0/cv1/cv2` zones while the CV cluster is powered off.
- **Silent failure is visible**: when no reported zone yields a usable temperature (including a missing `/sys/class/thermal`), an extra reading named `thermal_unavailable` is appended.
- **Power rails**: INA3221 hwmon directories under `/sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*/`. Channel `N` is a rail when both `in<N>_label` and `curr<N>_input` exist; `in<N>_input` (mV) and `curr<N>_input` (mA) are converted to V and A. Channels without a matching current file (such as a shunt-voltage summation channel) are skipped. No power monitor means no rail readings.

### Not reported

Disk usage and network interfaces are intentionally not reported: the standard `SensorReading` message has no suitable fields, and reusing `battery_percent` or other fields for them would mislead consumers.

## Dependencies and installation

- A Robonix workspace providing `rbnx` (for `rbnx codegen` and `rbnx path robonix-api`).
- Python 3.10 or newer with the `venv` module, and network access to PyPI during the build. The package code itself uses only the standard library. `scripts/build.sh` creates the package's own `.venv` (via `uv` when available, otherwise `python3 -m venv` + `pip`), installs `robonix-api` with its `codegen` extra into it from a private copy under `rbnx-build/`, and runs `rbnx codegen --python .venv/bin/python`. Nothing is installed system-wide and the Robonix workspace is not modified.
- Linux sysfs as exposed by NVIDIA Jetson Linux. Reading thermal zones and hwmon attributes normally needs no extra privileges.

Add the package to a deployment manifest, for example with a local path:

```yaml
primitive:
  - name: jetson_health
    path: /path/to/primitive-nvidia-jetson-health-rbnx
    config:
      stream_period_s: 1.0
```

`scripts/build.sh` runs `rbnx codegen` and prepares `.venv`; `scripts/start.sh` runs `python -m jetson_health.main` from that venv.

## Configuration

Documented in `config.spec`; defaults and validation in `jetson_health/config.py`. Unknown keys are logged and ignored; invalid values make `on_init` fail with an error message.

| Key                | Type                            | Default               | Meaning                                                      |
| ------------------ | ------------------------------- | --------------------- | ------------------------------------------------------------ |
| `sysfs_root`       | string                          | `/`                   | Root that contains `sys/` (tests, containers)                |
| `thermal_prefixes` | list of strings or comma string | `[cpu, gpu, soc, tj]` | Zone `type` prefixes to report (case-insensitive, non-empty) |
| `temp_min_c`       | float, °C                       | `-40.0`               | Lower bound of the plausibility window                       |
| `temp_max_c`       | float, °C                       | `150.0`               | Upper bound; must exceed `temp_min_c`                        |
| `stream_period_s`  | float, s                        | `1.0`                 | Interval between stream frames (minimum 0.05)                |
| `input_rail`       | string                          | `VDD_IN`              | Rail whose voltage fills `HealthState.voltage`               |

## Coverage matrix

Verification levels: **fake sysfs tested** = covered by the unit tests in `tests/` against a fake sysfs tree; **built + fake sysfs boot** = built with `scripts/build.sh` and run under `rbnx boot` on an aarch64 Ubuntu 22.04 VM (ROS 2 Humble) with the fake sysfs fixture; **VM real /sys boot** = same VM with `sysfs_root: /` (no thermal zones, no power monitor); **real device not verified** = not yet run on Jetson hardware. VM details and outputs: [`docs/validation-aarch64-vm.md`](docs/validation-aarch64-vm.md).

| Behaviour                                                       | Orin Nano Super layout                      | Other Jetson modules            | aarch64 VM (Ubuntu 22.04, Humble)                                     |
| --------------------------------------------------------------- | ------------------------------------------- | ------------------------------- | --------------------------------------------------------------------- |
| Thermal zones, whitelist, millidegree conversion                | fake sysfs tested; real device not verified | real device not verified        | built + fake sysfs boot                                               |
| Powered-off zone (-256 °C) and out-of-window values as -1       | fake sysfs tested; real device not verified | real device not verified        | fake sysfs tested (unit tests only)                                   |
| `thermal_unavailable` marker (no usable zone, no thermal class) | fake sysfs tested                           | fake sysfs tested               | VM real /sys boot                                                     |
| INA3221 rails (`VDD_IN`, `VDD_CPU_GPU_CV`, `VDD_SOC`) in V / A  | fake sysfs tested; real device not verified | real device not verified        | built + fake sysfs boot                                               |
| No power monitor: no rails, `voltage = -1`                      | fake sysfs tested                           | fake sysfs tested               | VM real /sys boot                                                     |
| Read-only: no writes, no external processes                     | fake sysfs tested                           | fake sysfs tested               | fake sysfs tested (unit tests only)                                   |
| `state` / `stream` wiring, lifecycle, config errors             | tested with faked `robonix_api`             | tested with faked `robonix_api` | built + fake sysfs boot (state call, 3 stream frames, clean teardown) |
| Build, start under `rbnx boot`, both contracts ACTIVE           | real device not verified                    | real device not verified        | built + fake sysfs boot; VM real /sys boot                            |

## Tests

Standard library only; runs on any OS (no Jetson, no Robonix needed):

```bash
python3 -m unittest discover -s tests -t .
```

`tests/fixtures/orin_nano_super/` is a fake sysfs tree with synthetic values in the Orin Nano Super layout; edge cases build temporary trees in the tests.

## Known limitations

- Each open stream occupies one worker thread of the provider's gRPC server (Robonix default pool: 8), so keep the number of concurrent stream subscribers small.
- Older Jetson Linux releases that expose the power monitor through a different driver (not `ina3221` hwmon) report no rails.

## License

Apache-2.0.
