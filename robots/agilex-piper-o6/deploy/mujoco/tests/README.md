# Deterministic integration tests

Driven by Robonix's own deterministic fake VLM (`testing/fake_vlm/server.py` in the Robonix checkout) against the real running stack: Atlas / Executor / Pilot / Soma / skill / primitive are all real, and leaf calls really travel MCP -> skill -> simulation HTTP -> MuJoCo; only the "planning" step is replaced by a script.

The scenarios cover four user-visible functions:

| File                            | User utterance                | Capability exercised                    |
| ------------------------------- | ----------------------------- | --------------------------------------- |
| `scenarios/01_list_skills.yaml` | What skills do you have       | `piper_linker.manipulation_list_skills` |
| `scenarios/02_scene_query.yaml` | What is on the table          | `piper_linker.manipulation_scene_query` |
| `scenarios/03_pick_place.yaml`  | Put the red cube on the right | `pick_object` -> `place_object`         |

## How to run

```bash
cd <deployment root>
# 1. Simulation service (called by the skill over HTTP)
MUJOCO_GL=egl PORT=8010 BRIDGE_WS_URL=ws://127.0.0.1:8775 \
  ./.venv/bin/python piper_linker_sim/server.py &

# 2. fake VLM (ROBONIX_SOURCE_PATH points at the Robonix checkout)
python3 "$ROBONIX_SOURCE_PATH/testing/fake_vlm/server.py" --port 18080 --scenarios tests/scenarios &

# 3. Boot the stack with the fake VLM
VLM_BASE_URL=http://127.0.0.1:18080/v1 VLM_API_KEY=fake VLM_MODEL=fake \
  rbnx boot --no-update-check -f robonix_manifest.yaml &

# 4. Run one by one (ask and chat share the same gRPC path)
rbnx ask --json "What skills do you have?"
rbnx ask --json "What is on the table?"
rbnx ask --json "Put the red cube on the right"
```

Note: the fake VLM's `pending_steps` persists per scenario name; a scenario that failed last time stays stuck at "wait for result", so restart the fake VLM process before re-running.

## Measured results (2026-09-17)

- All three scenarios finished with `state=1` (success); `pick_object` / `place_object` were polled by the Executor every 2 s through `<id>/status` until a terminal state. Leaf results follow the simulation task details: `Picked up <object label>` for pick and `Placed <object label> in <zone label>` for place. The object and zone display labels are Chinese strings kept in the simulation data for compatibility; the surrounding task-detail text is English.
- Simulation-side ground-truth check: the red cube moved from `(0.555, -0.250)` to `(0.551, 0.050)`, the right place-zone centre is `(0.555, 0.050)`, placement error 0.4 cm; the other two objects were not disturbed.
- Full traversal of the same chain (3 objects x 3 place zones, driving the simulation-side API directly): `tools/pick_place_matrix.py` was 9/9 successful, placement error 0.1-0.7 cm, single task 13-15 s of simulation time.

## Regression protocol for the 2026-12-18 continuous-trajectory build

- The "Measured results (2026-09-17)" above are a historical record of the early baseline, not a performance promise for the current build.
- The current `manipulation.py` `ArmTrajectory` uses C2 continuous joint trajectories, fusing one high/low trajectory each for picking and placing; isolated simulation over 7 object -> place-zone combinations x 2 repeats: 14/14 successful, maximum placement error 23.6 mm, joint acceleration RMS 6.604 -> 1.793 rad/s^2 and peak 125.45 -> 24.75 rad/s^2. The comparison and the real full-stack re-test are in [`../piper_linker_sim/README.md`](../piper_linker_sim/README.md).
- The key to a real full-stack regression is not just seeing `SUCCEEDED`: one must also wait for the official client's final natural-language reply to appear before sending the second round, and check `grasped/on_table` in `/state` and the red/green/blue object coordinates to confirm no object was accidentally swept by a neighbour. The detailed 2026-12-18 evidence and recording index are in the standalone source repository's 2026-12-18 re-test report and recordings; they are not part of this migration.
