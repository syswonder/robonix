# Visual checks and bounded steps on Go2-W

[Chinese guide](README-zh.md)

The Client exposes four operations under `robonix/service/go2w_visual_action/`. Start with `evaluate` to inspect one RGB frame without requesting motion. The native camera provides JPEG snapshots. Mini-JEV returns probabilities for a person, a prohibition sign and an obstacle.

| Operation  | Input                                     | Result                                                   |
| ---------- | ----------------------------------------- | -------------------------------------------------------- |
| `evaluate` | Optional `request_id`                     | One decision, probabilities and details in `result_json` |
| `run_step` | Optional `request_id`                     | Starts repeated checks and returns a `run_id`            |
| `status`   | The exact `run_id` returned by `run_step` | Latest decision, motion status and stop confirmation     |
| `cancel`   | The same `run_id`                         | Cancels the task and requests a stop for active motion   |

An empty request ID asks the service to generate one. Keep the returned run ID for the duration of the task.

## Connect the model

Supply the Mini-JEV runtime, weights and LoRA files separately in `GO2W_JEV_DIR`. Start a model server that serves `/health` and `/answer`. The native profile expects `GO2W_JEV_MODEL_URL=http://127.0.0.1:8765`.

```bash
cd "$GO2W_JEV_DIR"
.venv/bin/python laptop/start_model_server.py --host 127.0.0.1 --port 8765
```

For inference on the laptop, run the same server there. In another terminal on the laptop, set `GO2W_HOST` to the robot's SSH host and forward the loopback port.

```bash
ssh -N -o ExitOnForwardFailure=yes -R 127.0.0.1:8765:127.0.0.1:8765 "$GO2W_HOST"
```

Stop the previous server or tunnel before switching. Override `GO2W_JEV_MODEL_URL` in the launch shell for a different port. The model address is independent of Pilot credentials.

## What permits a step

The package defaults to `motion_enabled: false`, 0.1 m/s and 0.9 seconds. The [native deployment](../../robonix_manifest.yaml) configures the visual service for 0.25 m/s and one second. The chassis starts with `allow_motion: false`. The service never enables the chassis. Only an explicit operator request can enable a session.

Each cycle requires a fresh `front_camera` frame, valid LiDAR clearance, a healthy enabled chassis and probabilities below `clear_probability_limit` (default 0.35). The service checks freshness again after inference and before dispatch. Each cycle can request one step. The minimum interval between cycle starts is one second by default.

Missing range data skips a cycle. A person or a prohibition sign pauses motion. A sign hold can clear when the mean of three successive readings falls below 0.35. An obstacle or a blocked LiDAR reading holds the task until cancellation. A chassis response of `not_observed` or `not_dispatched` fails the task. Stop confirmation alone does not prove that a step occurred.

Inspect the reason for a `STOP` decision. Visual scores cannot establish physical clearance. Supervise the robot and keep manual takeover available throughout a motion test.
