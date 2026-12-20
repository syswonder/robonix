# Jev runtime observation in MuJoCo

Run from `testing/jev_runtime` on the simulation VM. This experiment uses
Python 3.10+ with httpx and the local Docker image
`mujoco-robonix-bridge:humble` (MuJoCo, EGL and Pillow). It does not run
SRDL, Executor, Pilot or a physical robot. No alerts control the simulation.

```bash
py=../../../robonix/services/verifiers/vlm_verifier/rbnx-build/venv/bin/python
"$py" -m unittest -v
"$py" run.py
```

The offline runner checks all five physics trajectories at accelerated speed.
Its constant normal stub ignores images, so misses and skipped checks are
expected. For a real run, export JEV_URL (HTTPS API base), JEV_MODEL and
JEV_API_KEY in the shell. Only the live mode sends simulated images to the
configured endpoint, up to four billable requests per episode. The local
proxy setting is specific to this VM.

```bash
https_proxy=http://127.0.0.1:7890 "$py" run.py --live --case drop
https_proxy=http://127.0.0.1:7890 "$py" run.py --live
"$py" score.py report/live-EXAMPLE
```

Each live episode runs for 20 simulated seconds at approximately real time.
Two position-controlled jaws move free blocks via friction. The goal is to
lift the red block and carry it rightward. The motion controller is scripted.
A camera publishes one image per simulated second. At seconds 4, 8, 12 and
16 the observer sends the most recent 3 or 4 images at two-second spacing.
Only timestamps and JPEGs enter the state. Instructions and choices are
identical across episodes. At most one request runs at once. A busy check is
skipped. The observer continues after an alert to measure subsequent decisions.

The script writes a new report directory with the sampled JPEGs, positions
in `frames/physics.jsonl`, a monotonic `events.jsonl` log and a summary.
Frame timestamps use simulation time. Request and arrival times use wall
time relative to receipt of the first frame. Responses at or after receipt
of frame 20 are late. HTTP and decoding failures are separate from uncertainty.

Labels follow the scripted event schedule, checked against recorded positions.
Normal transport stays normal. The wrong target is aligned at frame 4.
In the drop case the red block is raised at frame 10 and back on the table
by frame 11. The camera is blocked from frame 10 through 13 in the occlusion
case. In the stall case the gripper stops at frame 4 and qualifies as stalled
at frame 8. These are small, correlated test cases. The first matching alert
time is measured from episode start, not from physical fault onset.

## Stop and retry in the same simulation

`recovery.py` runs a separate experiment. Build the three Rust binaries from
the repository root. On the VM the verifier environment provides grpcio, MCP,
uvicorn, httpx, PyYAML, Pillow and generated Python clients. Install MuJoCo
in the ignored report directory for in-process control.

```bash
cargo build --locked -p robonix-atlas -p robonix-executor -p robonix-pilot
cd testing/jev_runtime
base=$PWD/../../../robonix/services/verifiers/vlm_verifier/rbnx-build
py=$base/venv/bin/python
uv pip install --python "$py" --target report/deps 'mujoco==3.3.7'
export MUJOCO_GL=egl PYTHONPATH=$PWD/report/deps:$base/codegen/proto_gen:$PWD/..
"$py" -m unittest test_monitor checks_recovery
for case in normal wrong drop stall occluded; do
    "$py" recovery.py --case "$case" || exit 1
done
https_proxy=http://127.0.0.1:7890 "$py" recovery.py --live --case wrong
```

Offline runs use scripted labels. Live runs use the same Jev settings and
image windows as the observer, with up to eight billable calls per episode.
Atlas loads a test-only pick contract from a private copy of the catalog.
Pilot uses a deterministic local planning endpoint. Executor dispatches
each pick over MCP. The simulated provider interrupts its own trajectory
and holds the measured jaw positions. It checks all four joint speeds
against 1 mm/s for 100 consecutive milliseconds within one simulated second.

Only a confirmed first stop for a wrong target, drop or stall permits one
corrective plan. Pilot receives the failed leaf through Executor. The next
pick opens and retracts the jaws, reads the simulated red block position,
then attempts a monitored grasp in the same scene. The corrective trajectory
uses simulator state. Jev sees only timestamps and images. A second fault,
an uncertain view, a missing reply at the next check or an unconfirmed stop
ends the task without another attempt. The occlusion test expects a failed
task. Success requires the red block above 15 cm and past x = 4 cm.

Inspect `report/recovery-*/motion.jsonl` for simulated times within each
attempt, measured speeds and final position. The same directory contains
JPEGs, Pilot events and service logs. These tests cover provider-side stops
in simulation. They do not exercise Executor cancellation RPCs, physical
braking or autonomous planning by a general-purpose model.
