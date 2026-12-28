# robonix/service/voiceprint

CAM++ speaker-identification service using sherpa-onnx, with CPU inference by default. It serves `robonix/service/voiceprint/identify`, which Liaison's voice-gating path calls, and the enrollment contracts `enroll`, `list`, and `delete`, which `rbnx chat` uses to manage enrolled speakers.

## Deployment configuration

Add the service to your robot deployment manifest (`robonix_manifest.yaml`):

```yaml
service:
  - name: voiceprint
    path: ${ROBONIX_SOURCE_PATH}/services/voiceprint
    config:
      data_dir: rbnx-build/data
      threshold: 0.55
      provider: cpu
```

Each key in `config:` takes priority over its environment fallback. All accepted fields, types, defaults, and bounds are defined in [`config.spec`](config.spec).

## Layout

```
services/voiceprint/
  config.spec                    # manifest config schema
  package_manifest.yaml
  voiceprint_service/            # Python package
    __init__.py                  # bootstraps gRPC stubs on first import
    engine.py                    # CAM++ ONNX embedding extractor
    service.py                   # gRPC servicers + entry point
  scripts/build.sh               # uv venv + codegen + model pre-download
  tests/                         # unittest suite
```

## Build

```bash
cd services/voiceprint
bash scripts/build.sh
```

The build phase:

1. Creates `rbnx-build/venv/` via `uv venv` + `uv sync`.
2. Runs `rbnx codegen --mcp` with the venv interpreter and import-tests the generated contract modules under `rbnx-build/codegen/`.
3. Downloads the CAM++ ONNX model into `rbnx-build/models/campplus_zh.onnx`. Downloads use the author's Hugging Face repository and GitHub release, verify SHA256, and publish the file only after verification. `HF_ENDPOINT` and `RBNX_GH_MIRROR` select mirrors; stalled transfers time out. Set `SKIP_MODEL_DOWNLOAD=1` to skip the model download and verification.

## Run

```bash
rbnx-build/venv/bin/python -m voiceprint_service.service
```

Environment variables:

| Variable               | Default                              | Meaning                                                                  |
| ---------------------- | ------------------------------------ | ------------------------------------------------------------------------ |
| `VOICEPRINT_DATA_DIR`  | `rbnx-build/data`                    | location of `enrolled.json`                                              |
| `VOICEPRINT_THRESHOLD` | `0.55`                               | cosine-similarity gate for `is_known`                                    |
| `VOICEPRINT_MODEL`     | `rbnx-build/models/campplus_zh.onnx` | CAM++ ONNX model path                                                    |
| `VOICEPRINT_PROVIDER`  | `cpu`                                | sherpa-onnx execution provider; use `cuda` with a compatible GPU runtime |

For GPU inference, install a GPU-enabled sherpa-onnx 1.13.4 build compatible with the board, driver and model into this package's venv after `rbnx build`, then export `VOICEPRINT_PROVIDER=cuda` before starting the service. Reapply the GPU runtime installation after rebuilding: the build script installs the default CPU wheel set. Installing `onnxruntime-gpu` alone does not replace the native runtime linked by sherpa-onnx.

Other provider strings are passed directly to sherpa-onnx; support depends on its build and the model. Startup logs show the requested provider, not proof of GPU execution: sherpa-onnx may fall back to CPU for unsupported providers or operators. Verify execution and recalibrate the similarity threshold before changing providers in a deployment.

Existing ECAPA enrollment vectors are incompatible with CAM++. Re-enroll users after upgrading. New `enrolled.json` records contain `"model": "campplus_zh"`. Legacy records without that marker or with another model are skipped with a warning on load; loading does not rewrite the file. Users can enroll again. Manifest `provider` overrides VOICEPRINT_PROVIDER, using cpu by default.

## Test

```bash
bash scripts/build.sh   # one-time; downloads CAM++ weights
rbnx-build/venv/bin/python -m unittest discover -s tests -v
```

The suite covers threshold configuration, concurrent enrollment, rollback when persisting fails, and model loading on activate and deactivate.

## Capability contracts

All four contracts are registered with Atlas under the `voiceprint` provider and share one gRPC listener; `list` is also exposed over MCP:

- [`identify.v1.toml`](../../capabilities/service/voiceprint/identify.v1.toml) — `Identify`
- [`enroll.v1.toml`](../../capabilities/service/voiceprint/enroll.v1.toml) — `Enroll`
- [`list.v1.toml`](../../capabilities/service/voiceprint/list.v1.toml) — `ListEnrolled`
- [`delete.v1.toml`](../../capabilities/service/voiceprint/delete.v1.toml) — `DeleteEnrolled`

`Enroll` rejects an existing speaker ID by default. Keystone sets `replace_existing` when updating a sample. Voiceprint checks the new name and voice against every other speaker and preserves the old sample if validation or persistence fails.

The IDL lives in [`capabilities/lib/voiceprint/srv/`](../../capabilities/lib/voiceprint/srv/). The listen ports are picked at startup and registered with Atlas; the bind address follows `ROBONIX_PROVIDER_BIND_HOST` (see the robonix-api README).
