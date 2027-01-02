# VLM Verifier

A generic visual result verification service. Provider ID: `vlm_verifier`. MCP contract: `robonix/service/verifier/verify`.

The service takes the latest RGB images before and after a capability through an Executor verification rule and asks a vision model whether the intended result is visible. It has no robot-specific grasp logic and does not move the robot.

## Deployment configuration

All configuration fields, types, defaults, and secret flags are formally defined in [`config.spec`](config.spec).

Add the service entry and verification rule to your deployment manifest. Merge these entries into the existing `service` list and `system.executor` mapping; do not create duplicate YAML keys or replace other providers.

For the default remote backend with `ROBONIX_LLM_CATALOG` set, omit the endpoint fields to resolve a catalog target, or set only `vlm.model` to a catalog id. `vlm.mode` selects the wire protocol: `vlm` accepts any chat-shaped protocol (`openai-responses`, `openai-chat`, `anthropic-messages`, `gemini-generate-content`), preferring Responses for the same provider/model/endpoint and then ranking by latency/price; `jev` requires `protocol: openrouter-decisions`. A complete explicit `vlm` block (`base_url`, `api_key`, `model`) takes precedence over the catalog and speaks `openai-chat` in `vlm` mode. The package hook uses the [catalog launcher](../../../pylib/robonix-api/robonix_api/llm/README.md#deployment) to restrict inherited environment variables.

```yaml
service:
  - name: vlm_verifier
    path: ${ROBONIX_SOURCE_PATH}/services/verifier/vlm_verifier
    config:
      vlm:
        base_url: ${VLM_BASE_URL}
        api_key: ${VLM_API_KEY}
        model: ${VLM_MODEL}

system:
  executor:
    listen: 0.0.0.0:50061
    verification:
      overlap: true
      rules:
        - target_contract_id: robonix/skill/pick/pick
          target_provider_id: pick
          verifier_provider_id: vlm_verifier
          verifier_args:
            camera_provider_ids: [orbbec_wrist_camera, head_camera]
```

| Field                               | Meaning                                                                                                                                                                               |
| ----------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `service[].name`                    | Provider ID used by `verifier_provider_id`.                                                                                                                                           |
| `service[].path`                    | Package directory containing `package_manifest.yaml`.                                                                                                                                 |
| `config.vlm.backend`                | Defaults to `remote`. Use `local` for SingVL in Jev mode on a BF16-capable NVIDIA GPU.                                                                                                |
| `config.vlm.optimization`           | Local only. Use `auto` (default), `none` (native PyTorch), or `orin` (require Orin kernels).                                                                                          |
| `config.vlm.model_path`             | Optional absolute path to the local snapshot.                                                                                                                                         |
| `config.vlm.base_url`               | API base URL for an explicit block, without the protocol path the verifier appends. A catalog entry supplies its own base URL.                                                        |
| `config.vlm.mode`                   | Defaults to `vlm`, which ranks the chat-shaped protocols, preferring Responses for the same provider/model/endpoint. Remote `jev` uses OpenRouter Decisions (`openrouter-decisions`). |
| `config.vlm.api_key`                | API credential for an explicit block; sent as a Bearer token in `vlm` mode. Catalog entries use their protocol's auth header.                                                         |
| `config.vlm.model`                  | Local Jev requires `inclusionAI/SingVL_S1_4B`. Remote deployments use an endpoint model ID or a catalog ID.                                                                           |
| `target_contract_id`                | Completed capability to verify. Required.                                                                                                                                             |
| `target_provider_id`                | Optional exact target provider filter. An exact rule takes precedence over a contract-only rule.                                                                                      |
| `verifier_provider_id`              | Exact verifier provider to invoke. Required.                                                                                                                                          |
| `verifier_args.camera_provider_ids` | Nonempty ordered list of distinct exact RGB camera providers for this rule.                                                                                                           |
| `verifier_args.camera_provider_id`  | Existing single-camera configuration, still supported. Supply exactly one of the two camera fields.                                                                                   |

The camera belongs in each Executor rule, not in the verifier service config. Different rules can use different cameras while sharing the same VLM Verifier. The service resolves the camera's ROS topic through Atlas; do not supply a topic name in either camera field. Whitespace is trimmed; duplicate or empty IDs are rejected. Every configured camera is required. A missing camera makes verification unavailable; the service does not silently drop a view. Cameras retain independent latest-frame caches, so the views are not guaranteed to be synchronized.

Credentials can be supplied through the deployment's existing environment:

```dotenv
VLM_BASE_URL=https://your-vlm-host.example/v1
VLM_API_KEY=your-api-key
VLM_MODEL=your-vision-model-id
```

These are placeholders. The Ranger deployment's `start.sh` already exports assignments from its `.env` file. The verifier receives the expanded values through lifecycle initialization; it does not read `.env` or Pilot config itself. Independent environment variable names may be used in the manifest if the verifier should use a different model or account.

### Local Jev with SingVL

The local backend runs inclusionAI/SingVL_S1_4B in this process. It uses the remote Jev instructions, criteria, action context and camera order. The local reader receives the JPEGs directly. Each camera supplies one BEFORE and one AFTER image. Configure one or two cameras per rule. The verifier rejects a local rule with more than two cameras before acknowledging the BEFORE request. One inference can run and one can wait. Additional requests fail without falling back to a remote model.

Local inference needs a BF16-capable NVIDIA GPU and a CUDA build of PyTorch with matching torchvision in the package environment. We tested PyTorch 2.10.0, torchvision 0.25.0 and CUDA 12.6 on Jetson AGX Orin.

Run setup from the package directory. Remote deployments skip the second command.

```bash
bash scripts/build.sh
bash scripts/setup_singvl.sh --optimization auto
```

Use the same mode for setup and `config.vlm.optimization`. Both default to `auto`.

- `auto` tries to build the kernels on Jetson Orin (sm_87). At startup, the verifier uses them if they load on Orin. Otherwise it runs native PyTorch.
- `none` skips compilation and runs native PyTorch even if the Orin kernels are installed. It needs no nvcc.
- `orin` requires sm_87 and the optimized kernels. Setup needs nvcc under `/usr/local/cuda/bin` or `$CUDA_HOME/bin`. A missing compiler fails setup. Missing kernels fail startup.

Setup installs optional dependencies under `rbnx-build/singvl`, downloads missing files from revision `c0846efa6a53bd21537f0f78e262dadcdabf39f7` to `~/.cache/robonix/singvl-s1-4b`, checks both weight shards and warms up the model. To reuse a complete snapshot, pass its absolute path after the options and set the same `model_path` below. Rerun setup after clearing the build directory. Keep weights outside the checkout.

Use this service entry with the existing Executor verification rules.

```yaml
service:
  - name: vlm_verifier
    path: ${ROBONIX_SOURCE_PATH}/services/verifier/vlm_verifier
    config:
      vlm:
        mode: jev
        backend: local
        optimization: auto
        model: inclusionAI/SingVL_S1_4B
        # model_path: /models/singvl-s1-4b
```

Local Jev needs no API key, endpoint or model catalog. Startup warms the BF16 model and logs the selected optimization. Shutdown releases the model. The image budget is 307,200 pixels per frame. On the optimized path, CUDA graphs cache at most two exact prompt and grid combinations. Other inputs use the same accelerated operators without graph replay. A local initialization or inference error never triggers a remote request. Test the verification rule against representative successes and failures before relying on the result.

To switch back, replace the complete `vlm` block with a remote example below. Remote configurations default to `backend: remote`. Remote mode ignores the optional SingVL dependencies and requires no CUDA installation. After setup, set `SINGVL_NATIVE_TEST=1` when running the unit tests to exercise native inference on the default checkpoint. Set `SINGVL_ORIN_TEST=1` to exercise the Orin kernels and graph replay. Both tests vary the images and prompts.

### Jev through the catalog

To use Jev for visual verification, add an OpenRouter Decisions entry to the model catalog, then set only `mode: jev` (and optionally `model: <catalog id>`):

```yaml
# in the catalog file referenced by ROBONIX_LLM_CATALOG
models:
  - id: openrouter/jev-1.14
    provider: openrouter
    protocol: openrouter-decisions
    base_url: https://openrouter.ai/api/alpha
    model: typesafe/jev-1.14
    api_key_env: OPENROUTER_API_KEY
    features: {vision: true}
    context: 262144

# under the service's config
vlm:
  mode: jev
```

The catalog supplies the endpoint, model and key; `ROBONIX_LLM_CATALOG` is set by the deployment, and the launcher forwards `OPENROUTER_API_KEY` because it is the entry's `api_key_env`. `mode: jev` never selects a chat-shaped entry, and `vlm` mode never selects an `openrouter-decisions` entry; a mismatch is an initialization error. Other consumers try the chat-shaped protocols, so a Decisions entry cannot be selected for them.

### Explicit Jev endpoint

A complete explicit block bypasses the catalog:

```yaml
vlm:
  mode: jev
  base_url: ${JEV_URL}
  api_key: ${JEV_API_KEY}
  model: ${JEV_MODEL}
```

Export JEV_URL, JEV_MODEL, and JEV_API_KEY before launching Robonix. For OpenRouter, use https://openrouter.ai/api/alpha as the base URL and typesafe/jev-1.14 as the model. The verifier appends /decisions.

Deleting a verification rule disables verification for that target. Merely starting the service does not enable verification. The current Ranger arm-grasp profile enables only `pick`, not `put_down`.

## Runtime flow

1. For provider ID `vlm_verifier`, Executor first invokes this interface with `phase: "before"` and waits for capture acknowledgement before running the cap. Executor then waits for the target capability to finish. A failed target returns its original failure without invoking a verifier.
2. After a successful target call, Executor matches a verification rule and invokes the configured verifier over MCP with `phase: "after"` before emitting the final node state.
3. The verifier parses the action description, arguments, output, and camera provider from the request.
4. It queries Atlas for each exact provider's `robonix/primitive/camera/rgb` capability on first use. It keeps one Channel and ROS 2 subscription per camera provider and reads its latest cached frame. There is no snapshot RPC, default-topic fallback, or camera substitution.
5. It captures the configured cameras concurrently within the shared observation deadline, converts each image into JPEG, and saves the exact JPEG with private file permissions under `$SCRIBE_LOG_DIR/vlm_verifier-frames/`, and sends those saved before and after images as separate images labelled by camera provider and execution phase, with the action context, to the configured model.
6. In VLM mode the model must return exactly `observable` (boolean), `passed` (boolean), and a nonempty `detail`. A result with `observable=true` becomes the existing two-field Verify response. `observable=false` requires `passed=false` and raises a verifier error with the fixed reason `insufficient visual evidence`. The raw model explanation is not included in this error. In Jev mode, `success` passes, `failure` rejects with empty detail, and `uncertain` produces the same insufficient-evidence error. Every judgment writes one `vlm_verifier`/`judge` record to `ROBONIX_LLM_METRICS_DIR`; Local Jev records the reader's token counts with host `local`. OpenRouter's `input_tokens`, `output_tokens` and `input_tokens_details.cached_tokens` become the record's token counts.

The existing `overlap` controls only the after request. When enabled, later actions may affect the cached image read by after and can execute before a rejection. Camera capture keeps its original latest-frame behavior.

Pending before images are limited to 64 calls and 64 MiB of JPEG data. Each capture removes entries older than one hour. A duplicate pending `call_id` is rejected without replacing its images. When either capacity limit is reached, the oldest entries are evicted; a single camera set larger than 64 MiB is rejected. An after request whose before images expired or were evicted makes verification unavailable. These limits also bound images left by failed or cancelled calls that never issue after; they do not change camera sampling.

A passing response looks like this:

```json
{
  "passed": true,
  "detail": "The specified red bottle is visibly held by the gripper."
}
```

The image must provide clear evidence. For picking, the specified object must visibly be held, not just touched or nearby. For placement, it must visibly be at the intended destination. Clear evidence of a wrong object, empty grasp, or wrong destination returns `passed=false`. An invisible target or insufficient evidence in all relevant after views makes verification unavailable. One occluded view does not invalidate sufficient evidence in another. Before images are context only and may show another view or no target. The intended result is defined jointly by `target_contract_id`, `target_description`, and `target_args`. The original capability's success flag is not visual proof. For a wrist-mounted camera, two opposing jaw tips visibly flanking or contacting the target can establish a grasp without the complete gripper body being in frame. Two snapshots cannot establish continuing grip stability.

| Outcome                                 | Executor result                                                                                                 |
| --------------------------------------- | --------------------------------------------------------------------------------------------------------------- |
| `passed=true`                           | Success with the original capability output.                                                                    |
| `passed=false`                          | Failure. The error states that the provider reported success and verification rejected the result.              |
| Verification unavailable after dispatch | Failure. The error states that the provider reported success and gives the reason verification was unavailable. |
| Before-image capture fails              | Failure. The error states that the capability was not dispatched.                                               |

After-dispatch rejection and unavailability preserve the original provider output.

Concurrent requests share the latest image cached for their selected camera. ROS subscriptions and Atlas channels remain open until service shutdown. Logs correlate requests and saved frame paths with `call_id`; credentials and model responses are not logged. Frame files accumulate until the operator removes them. Under `rbnx boot`, `SCRIBE_LOG_DIR` defaults to the deployment's `rbnx-boot/logs` directory.

## Request contract

Executor constructs the request automatically; ordinary deployments do not need to write `args_json` by hand.

```text
string call_id
string args_json
---
bool passed
string detail
```

The decoded `args_json` envelope is:

```json
{
  "phase": "after",
  "target_provider_id": "pick",
  "target_contract_id": "robonix/skill/pick/pick",
  "target_description": "Pick up the red bottle",
  "target_args": {"object_name": "red bottle"},
  "target_output": {"success": true},
  "verifier_args": {"camera_provider_id": "orbbec_wrist_camera"}
}
```

`phase` must be `before` or `after`; before uses null for `target_output`. The description and provider/contract IDs must be nonempty strings. `target_args` and `target_output` are required and retain Executor's parsed JSON values or original strings.

## Requirements and limits

- Linux and ROS 2, defaulting to Humble; system Python with matching `rclpy` and `sensor_msgs`. Pillow and the other Python dependencies are installed at build time.
- `ROS_DISTRO` selects an installed ROS distribution. `RMW_IMPLEMENTATION` and `ROS_DOMAIN_ID` must match the camera.
- The first request for a camera waits for its first delivered frame; later requests immediately use the latest frame held by the shared subscription.
- Supported image encodings: `rgb8`, `bgr8`, `rgba8`, `bgra8`, and `mono8`. Dimensions, row stride, and payload length are validated. Depth and camera intrinsics are not required. Conversion does not depend on cv_bridge.
- Fixed deadlines: 50 seconds overall, 5 seconds for observation, and 40 seconds for VLM evaluation, below Executor's 60-second verification timeout. These are implementation constants, not configurable YAML fields.
- Two ordered images per configured camera and one model request per completed verification. Only `mode: vlm` requires support for `temperature: 0`. No retries or multiple-view voting.

## Build and start

Initialize the IDL submodules from the Robonix checkout:

```bash
# Initialize the interface submodules used by the package build.
git submodule update --init capabilities/lib/common_interfaces capabilities/lib/rcl_interfaces capabilities/lib/unique_identifier_msgs
```

With `uv`, `rbnx`, and `robonix-codegen` on PATH, run from this package:

```bash
# Build the verifier environment and generate its interface types.
bash scripts/build.sh
```

The build uses system Python with system-site-packages for ROS compatibility. It generates interfaces from this checkout using an isolated CLI configuration under `rbnx-build/cli`, without changing global rbnx setup.

Start the package through the deployment lifecycle. Its manifest runs `scripts/start.sh`; no dependencies are installed at runtime. Running that script alone does not provide the VLM configuration normally supplied by lifecycle initialization.

The Ranger arm-grasp entry point selects `~/lgw/robonix` by default, configures a profile-local `ROBONIX_HOME`, and uses that checkout's debug Executor. Build it once from the repository root with:

```bash
# Build the Executor used by the deployment and integration test.
cargo build -p robonix-executor
```

`ROBONIX_ARM_GRASP_SOURCE_PATH` can select another built checkout. The current robot profile already contains the verifier service and pick rule. Its existing `start-arm-grasp.sh` starts the robot stack, including hardware.

## Tests

From this package directory:

```bash
# Load the installed ROS environment.
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
# Make package sources and generated interface types importable.
export PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
# Run package-local unit tests without an external model.
rbnx-build/venv/bin/python -m unittest discover -s tests -v
# Exercise real ROS and MCP with a local simulated model endpoint.
rbnx-build/venv/bin/python tests/smoke_mcp.py
```

To include a real Atlas and the built Executor:

```bash
# Include the built Executor and real Atlas in the simulated integration test.
VLM_TEST_EXECUTOR_BIN="$PWD/../../../target/debug/robonix-executor" \
  rbnx-build/venv/bin/python tests/smoke_mcp.py
```

The smoke tests use a synthetic ROS camera, real MCP HTTP, and a simulated model endpoint. Set `VLM_TEST_DECISIONS=1` to exercise Jev mode. The Executor checks cover single and multiple cameras, synchronous and overlap verification, pass, rejection, insufficient evidence, malformed model results, and missing cameras. They assert one terminal state and preserved original output. Test processes are cleaned up; these tests do not control the physical arm.

Physical acceptance remains operator-owned: test a correct grasp, an empty grasp, a wrong object, and an invisible target. The configured camera must see the final gripper/object state after the skill has finished.
