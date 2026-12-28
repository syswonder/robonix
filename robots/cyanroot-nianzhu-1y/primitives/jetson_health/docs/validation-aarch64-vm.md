# Validation: aarch64 Ubuntu VM under `rbnx boot`

Bench run on 2026-11-17. The VM is not a Jetson: it has no thermal zones and no INA3221, so the fake sysfs fixture stood in for Jetson hardware and the real `/sys` run checked the "nothing available" path. `<bench>` below is the bench working directory; `<pkg>` is this repository checked out inside it.

## Environment

| Item              | Value                                                                        |
| ----------------- | ---------------------------------------------------------------------------- |
| Architecture / OS | aarch64, Ubuntu 22.04.5 LTS                                                  |
| ROS 2             | Humble installed (not used by this package)                                  |
| Python            | 3.10.12 (system), package `.venv` created by `scripts/build.sh` without `uv` |
| Robonix CLI       | `rbnx 0.1.0`                                                                 |

## Deployment

A bench deployment with only `system.atlas` (soma is added by `rbnx boot` for any primitive) and this package, `config.sysfs_root` set to either the fixture or `/`:

```yaml
manifestVersion: 1
name: jetson-health-bench
system:
  atlas:
    listen: 127.0.0.1:50051
primitive:
  - name: jetson_health
    path: <pkg>
    config:
      sysfs_root: <pkg>/tests/fixtures/orin_nano_super   # or: /
```

A minimal `soma.yaml` and a one-link URDF sat next to the manifest (same shape as the Robonix `testing/fixtures/test_ci` fixture).

## Results

1. `bash scripts/build.sh` exited 0. Last lines:

   ```text
   [codegen] Python: <pkg>/.venv/bin/python (3.10.12)
   [codegen] grpc_tools.protoc → <pkg>/rbnx-build/codegen/proto_gen
   [codegen] validated 86 generated Python modules
   [codegen] done — proto+stubs
   [build] done.
   ```

2. `rbnx validate <pkg>` passed (`✓ Manifest validation passed`).

3. `rbnx boot` with the fixture; `rbnx caps -v`:

   ```text
   ● jetson_health [ACTIVE] robonix/primitive/health
       └─ robonix/lifecycle/driver (grpc)
       └─ robonix/primitive/health/state (grpc)
       └─ robonix/primitive/health/stream (grpc)
   ```

4. `health/state` through Atlas `ConnectCapability`: 9 readings (`cpu-thermal` 45.5 °C … `tj-thermal` 46.0 °C, `VDD_IN` 5.08 V / 1.21 A, `VDD_CPU_GPU_CV`, `VDD_SOC`), `voltage` 5.08, `charging` false, `remaining_s` -1. `health/stream` delivered 3 frames at 1 s.

5. `rbnx boot` with `sysfs_root: /`: provider ACTIVE, init logged `no usable thermal zone under /`; `health/state` returned only `thermal_unavailable` with every field -1 and `voltage` -1; the stream kept running.

6. Teardown: the first run exposed `on_shutdown` returning `None` (`Driver(CMD_SHUTDOWN)` failed). After the fix the second run ended with `shutdown jetson_health via Driver(CMD_SHUTDOWN): terminated` and no leftover processes.
