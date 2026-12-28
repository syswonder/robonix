# Piper + right Linker Hand O6 (Modbus) MuJoCo simulation

Model composition: Piper standard edition (6-DOF arm) + dexterous-hand adapter (39 mm diameter coaxial mounting plate, 17.5 mm thick, converted from the adapter STEP CAD) + right Linker Hand O6 (11 joints / 6 independently driven / 5 coupled). The hand base is mounted 17.5 mm in front of the link6 flange (coaxial). Data provenance and the change record: [PROVENANCE.md](PROVENANCE.md).

The scene is a **workbench pick-and-place cell** (`scene.xml` is self-built, not official data): the arm **sits on** a tabletop (tabletop and arm base in the same plane, z=0). Two rows sit on the tabletop: at x=0.555 a row of 3 graspable task objects (**5 cm cross-section / 9 cm tall**, with freejoints) - red cube / green box (5 x 5 x 9 cm), blue cylinder (dia. 5 x 9 cm), **18 cm apart**; at x=0.40 a row of 3 purely visual place-zone markers (left/center/right, 20 cm apart).

> WARNING: The dimensions, spacing and positions were derived for this hand, not picked arbitrarily:
>
> - **18 cm spacing**: in the flat-grasp pose the open thumb sweeps 12 cm toward the palm side (thumb tip 12.1 cm from the object centre + neighbour half-width 2.5 cm); at 15 cm it already touched the neighbouring object in measurements. The two rows are separated for the same reason.
> - **The row starts at y = -0.255**: moving further toward -y increases the IK residual of the grasp pose; when the fingers close the object is pushed crooked by 30 deg, and it falls over when placed.
> - **5 cm cross-section**: a 3 cm square column tips over too easily - as soon as the clamping force exceeds 0.15 N (= weight x half-width / grasp height) it pushes the column over; measured already tilted by 18 deg when picked, it inevitably falls when put on the table.
> - **9 cm tall**: tall enough to get a grip on, and also ensures the thumb does not reach the tabletop first when the palm is laid flat.

There are also two cameras, `table_cam` (overview of the workspace) and `front_cam` (front view).

Why the object size/spacing is what it is: see the "How grasping works" section of [`../skills/piper_linker/CAPABILITY.md`](../skills/piper_linker/CAPABILITY.md).

## Three ways to view the simulation

```bash
cd piper_linker_sim        # run from the deployment root

# 1) Native MuJoCo window + HTTP API -- Robonix and the window drive the same instance
DISPLAY=:1 NATIVE_VIEWER=1 PORT=8010 BRIDGE_WS_URL=ws://127.0.0.1:8775 \
  ../.venv/bin/python server.py

# 2) HTTP-only service (headless); browser shows WebGL live geometry, old MJPEG page at /legacy
MUJOCO_GL=egl PORT=8010 ../.venv/bin/python server.py

# 3) Model only, without the Robonix interface (old main.py)
python main.py
```

With `NATIVE_VIEWER=1` physics steps in the main thread's window loop (GLFW requires it), while uvicorn serves the HTTP API from a background thread; `MUJOCO_GL` automatically switches to `glfw`. Drag with the mouse in the window to change the view, same as with `main.py`.

> Note that 1 and 2 are **mutually exclusive ways to start**: running both processes gives two independent simulations, and Robonix only drives the one it is connected to (determined by `BRIDGE_WS_URL`/port).

## Access from a browser on the LAN (web viewer)

```bash
cd piper_linker_sim        # run from the deployment root
MUJOCO_GL=egl PORT=8010 uv run server.py
```

The service listens on `0.0.0.0:8010` (8000 is used by other local services) and prints a copyable access address at startup. **By default `/` is the WebGL live 3D page** (`web/index.html` + vendored Three.js r180):

- It renders the visual mesh geometry of the compiled MuJoCo model (`/web/scene.json`, gzip about 5.2 MB, 100 drawable geoms, 479,276 triangles; not MJPEG, not a pre-recorded animation, and it does not reuse old frames).
- The browser reads rigid-body poses and joint readings from the compact binary `/web/state.bin` 60 times per second (about 4.8 KB/frame, layout below); it comes directly from the same native MuJoCo `model/data` as the skill's physical state. Only one state request may be in flight at a time, paced by an independent timer and not occupying the render callback.
- The WebGL render loop submits on a 60 Hz cadence, takes only the newest state frame and merges intermediate old frames. The HUD's **interface refresh** counts WebGL frames actually submitted, and `sync xx Hz` counts completed binary state syncs, instead of the old behaviour of treating HTTP request completions as render frame rate. The HUD shows simulation time, real render frame rate, contact count, J1-J6; the old `/web/state` JSON endpoint is kept for script compatibility.
- Mouse: left button rotates, right button pans, wheel zooms; preset views: default / hand close-up / top / side.
- The old MJPEG interactive page is kept at `/legacy` (adjust joints, switch hand gestures/arm poses, view contact forces, etc.), for compatibility and diagnostics only, not as the new front end for final screen recordings.

Open the address printed at startup from a browser on another device, for example `http://192.168.1.100:8010`.

## HTTP API

| Endpoint                                  | Description                                                                                        |
| ----------------------------------------- | -------------------------------------------------------------------------------------------------- |
| `GET /state`                              | State snapshot: qpos/qvel/ctrl/ncon/force/eef + `objects` (table object list) + `task`             |
| `POST /control`                           | Write 12 actuator targets (6 arm + 6 hand)                                                         |
| `POST /sim`                               | `pause` / `play` / `step` / `reset` / `speed`                                                      |
| `GET /objects`                            | Table object list (name/colour/shape/world coordinates/in hand or not) + place zones               |
| `GET /cameras`, `GET /camera/{name}/info` | Camera list; intrinsics K + extrinsics (position/rotation)                                         |
| `GET /camera/{name}/frame.jpg`            | Single RGB snapshot (JPEG), `?width=&height=&quality=`                                             |
| `POST /manipulation/pick`                 | `{target}` -> `{accepted, run_id, message}` (async)                                                |
| `POST /manipulation/place`                | `{location}` -> `{accepted, run_id, message}` (async)                                              |
| `POST /manipulation/pick_and_place`       | `{target, location}` (async)                                                                       |
| `GET /manipulation/status`                | `?run_id=` -> `{known, state, detail}`                                                             |
| `POST /manipulation/cancel`               | Cancel the current task                                                                            |
| `GET /stream.mjpg`                        | MJPEG live stream                                                                                  |
| `GET /web/`, `GET /legacy`                | Default WebGL live view; old MJPEG interactive page                                                |
| `GET /web/scene.json`, `GET /web/state`   | Drawable geometry of the compiled model (gzip cached); live pose/state JSON (script compatibility) |
| `GET /web/state.bin`                      | Compact binary state frame used by the default WebGL front end (about 4.8 KB, `no-store`)          |

`/web/state.bin` is a little-endian fixed-size header followed by a pose array; the header `struct.Struct("<4sIIId6f")` is 48 bytes in total:

| Offset | Type                   | Content                                               |
| -----: | ---------------------- | ----------------------------------------------------- |
|      0 | 4 bytes                | Magic `RBS1`                                          |
|      4 | uint32                 | `ngeom` (currently 100)                               |
|      8 | uint32                 | `ncon` contact count                                  |
|     12 | uint32                 | Flags, bit0 means paused                              |
|     16 | float64                | Simulation time `time`                                |
|     24 | 6 x float32            | Arm joints `arm_rad`                                  |
|     48 | `ngeom` x 12 x float32 | Per geom: `x,y,z` and a row-major 3x3 rotation matrix |

The frame length is always `48 + ngeom x 48` bytes (currently 4848 bytes), replacing the roughly 20 KB JSON pose array.

```bash
curl http://127.0.0.1:8010/objects
curl -X POST http://127.0.0.1:8010/manipulation/pick \
  -H 'Content-Type: application/json' -d '{"target":"red cube"}'
curl "http://127.0.0.1:8010/manipulation/status?run_id=<id>"
curl -o /tmp/table.jpg http://127.0.0.1:8010/camera/table_cam/frame.jpg
```

Set all 12 actuator targets:

```bash
curl -X POST http://127.0.0.1:8010/control \
  -H 'Content-Type: application/json' \
  -d '{"ctrl":[0,1.57,-1.3485,0,0,0,0,0,0,0,0,0]}'
```

The first 6 are Piper actuators and the last 6 are the Linker Hand independent finger actuators (thumb rotation, thumb flexion, index/middle/ring/pinky flexion; 0 = open, 1.6 = maximum flexion; DIP/IP joints couple at 0.89/1.86 ratios).

## Pick and place

`manipulation.py` implements the whole pick/place pipeline inside the simulation process: 6-joint arm IK (damped least squares + line search + random restarts; the expensive solve runs asynchronously in a background thread), grasp pose solving, the task state machine and failure detection. Target joint trajectories are generated uniformly by `ArmTrajectory`: a quintic polynomial for a single segment, a clamped cubic spline for multiple waypoints, composite quintic time scaling, zero start/stop velocity and acceleration, continuous interior waypoints; at the end it waits until the physical joints meet `tol=0.035 rad`, `vtol=0.03 rad/s` before moving on. `MoveArm`, `GoHome` and Cartesian alignment all use this C2 trajectory; the old constant-speed `slew_arm` branch has been removed, so there are no more sudden starts/stops with square velocity pulses in each segment. Picking fuses "approach high -> low" into one continuous arc, placing fuses "transfer high -> lower low" into one continuous arc; the low-position palm alignment / hand closing / tactile check and the placement acceptance are not relaxed. The pick sequence matches `direct_down` of the real-robot reference flat-grasp implementation (`catch_with_linker_hand_flat.py`, source-only, not migrated): original flat-grasp orientation -> open hand -> above the grasp point -> vertical descent -> palm closed-loop alignment -> make fist -> tactile check -> lift in the original pose. **The grip is real finger contact-force friction clamping**, with no suction or constraint fallback; failing to grasp is a genuine failure. Details (why not Jacobian servo, how the grasp pose is chosen, failure criteria) are in [`../skills/piper_linker/CAPABILITY.md`](../skills/piper_linker/CAPABILITY.md).

Regression checks (re-run after changing the scene layout or grasp constants):

```bash
../.venv/bin/python tools/reliability_audit.py    # reliability audit (see below)
../.venv/bin/python tools/pick_place_matrix.py    # 3 objects x 3 place zones
../.venv/bin/python tools/test_manip.py "pick:red cube" "place:right"
../.venv/bin/python tools/ik_reachability.py       # reachability of the new layout (run first after changing the scene)
../.venv/bin/python tools/fit_grasp.py             # rescan grasp geometry constants A/B
../.venv/bin/python tools/snap_grasp.py task_red_cube  # take four views of the grasp pose
```

> Note: `fit_grasp.py` / `fit_object.py` are **geometric** screening (how far the fingers would enter the object when closing freely). Always verify with the physical results of `reliability_audit.py` afterwards -- a position that is "just right" geometrically may not hold physically.

## Continuous-trajectory measurements (2026-12-18)

Isolated simulation, same script, same single worker, red cube -> right side, taking one clean recording before and after; smoothness is computed from first/second differences of the actual joint trajectory. `006b5c1` is the old segmented speed-limited build; the current build is the C2 continuous-trajectory build (only `manipulation.py` changed; pick/place acceptance thresholds unchanged).

| Metric                                                      | `006b5c1` old motion | Continuous-trajectory build |             Change |
| ----------------------------------------------------------- | -------------------: | --------------------------: | -----------------: |
| Task result                                                 |            SUCCEEDED |                   SUCCEEDED |                  - |
| Simulation time                                             |              63.62 s |                     58.86 s |              -7.5% |
| Isolated-run wall-clock                                     |              10.76 s |                     10.56 s |              -1.9% |
| Maximum joint acceleration (control-period difference)      |       125.45 rad/s^2 |               24.75 rad/s^2 |         **-80.3%** |
| Joint acceleration RMS                                      |        6.604 rad/s^2 |               1.793 rad/s^2 |         **-72.8%** |
| Obvious start/stop events (velocity direction/pause events) |                   12 |                           6 |           **-50%** |
| Placement XY error (limit 30 mm)                            |             12.84 mm |                    13.91 mm | still about 1.4 cm |

Also ran a reliability regression of 7 kinds of "3 task objects x available place zones" x 2 repeats: 14/14 `SUCCEEDED`, maximum placement error 23.6 mm. Timings of the concurrent matrix are affected by CPU contention and are not used for the speed-up conclusion above.

**Real Robonix full-stack re-test** (`rbnx boot` + native MuJoCo + bridge + official client, 2026-12-18): in the same session, text input (1) `Pick up the red cube`, wait for the natural-language reply confirming the pick has finished, then input (2) `Put it on the right`.

| Stage                | Send -> physical success (incl. Pilot order intake) | Executor planned duration | Result                                                               |
| -------------------- | --------------------------------------------------: | ------------------------: | -------------------------------------------------------------------- |
| Pick up the red cube |                                             36.79 s |                   33.08 s | `a86517d8` SUCCEEDED, red `[0.1517,-0.0049,0.1279]`, `grasped=true`  |
| Put it on the right  |                                             31.15 s |                   29.00 s | `5a25c425` SUCCEEDED, red `[0.4005,-0.1911,0.0449]`, `grasped=false` |

The placement target was `[0.40,-0.20]`, planar error 8.9 mm, and the object rested normally on the table; green and blue did not move at any point. Both rounds' final natural-language replies from the official client arrived (2.55 s / 6.61 s after physical success respectively). Compared with the full-stack recording of the earlier async speed-up commit `006b5c1` (32.0 s + 22.6 s), this run is smoother but slower: real text-task physical time totals about 67.9 s, 13.3 s more than the old build's about 54.6 s. This is the trade-off of trading smooth acceleration for stability; if only the fastest wall-clock mattered, one should return to the previous build or keep tuning the speed limits, rather than treating two single recordings under different loads as a strict benchmark.

## Frame rate / no dropped frames during recording (historical issue record)

The earliest IK (damped least squares + multi-seed scan) ran synchronously in the physics loop: hard targets (outside the table, near the grasp pose) would run through the whole seed table, **up to 4.2 seconds for a single solve** -- the symptom was a stuttering window and massive dropped frames in MJPEG and recordings.

After that IK first got a budget and became "continue solving across frames", and is now further moved to a background thread: `Kinematics.ROUND_BUDGET_S` bounds the total time of all IK solves in one `update()`, `SEED_BUDGET_S` bounds a single seed; if it does not solve within budget, this frame does not advance the waypoint, and **the next frame continues scanning from the seed where it stopped** (cursor `last_seed_index`), so precision is not lost, the step's motion just starts tens of milliseconds later. If the whole table is scanned and it is still unreachable, it "escalates" (temporarily raises the budget and rescans) to avoid declaring unreachable falsely because of truncation.

Measurements at the time (9 pick/place tasks, 25,214 frames), kept as history:

|                               | Before the change | After the change     |
| ----------------------------- | ----------------- | -------------------- |
| Longest single frame          | **4212 ms**       | **30.8 ms**          |
| Frame time p99                | -                 | 12.7 ms              |
| Frame time median             | 0.9 ms            | 0.78 ms              |
| >16 ms (60 fps dropped frame) | 0.8%              | **0.01%** (3 frames) |
| >33 ms (30 fps dropped frame) | occurred          | **0**                |

Rendering itself is not the bottleneck (1280x720 EGL 5.5 ms/frame, 180 fps ceiling).

### WebGL front-end refresh-rate audit (2026-12-18)

The old WebGL HUD labelled "the number of `/web/state` JSON requests completed per second" as "interface refresh", and polling was attached to `requestAnimationFrame`. That number dropped to single digits during real full-stack screen recordings; it is neither the actual WebGL submission frame rate nor evidence that the picture keeps up with the state. Now the two are measured separately and each is optimized:

- Rendering: a single `setAnimationLoop`, submitting on a 60 Hz cadence budget; the HUD counts the actual number of `renderer.render()` calls.
- State: `/web/state.bin` binary float32 frames (4.8 KB, removing the serialization, `JSON.parse` and per-element rounding of about 20 KB of JSON); one request in flight, `setTimeout` schedules the next after completion, no longer dragged along by the render frame callback; the render loop only consumes the newest state, old frames can be dropped without blocking.

Measured on this machine with hardware-accelerated Microsoft Edge (ANGLE + RTX 5070 Laptop GPU, headless but with the real GPU enabled) on a 1920x1040 picture; recording load was Playwright `recordVideo`:

| Scenario                                                                        |                        WebGL actual render |                 State sync completed |    Latest state applied to picture | HUD interface refresh |
| ------------------------------------------------------------------------------- | -----------------------------------------: | -----------------------------------: | ---------------------------------: | --------------------- |
| New build, full-size single-page recording 12 s                                 |     59.49 fps average, lowest window 58.53 |     45.65 Hz average (windows 20-59) | 41.20 Hz average, lowest window 16 | 59-60 fps             |
| New build, official Client + WebGL side by side, 1920x1040 recording 12 s       | **59.63 fps average, lowest window 58.70** |                 **54.66 Hz average** |               **50.80 Hz average** | **59-60 fps**         |
| New build, 960x520 recording while actually executing `pick(red cube)` for 15 s |     59.39 fps average, lowest window 57.92 | 42.44 Hz average (windows 11.8-61.1) |                   38.23 Hz average | 58-60 fps             |
| New build, no recording, 1440x900, WebGL single page only, 10 s                 |                          59.26 fps average |                     57.20 Hz average |                   53.86 Hz average | 59-60 fps             |

With side-by-side recording, the average per-window round trip of state requests was about 10.05 ms; single-request tail latency increases during grasp motion, the state-sync window average is about 42 Hz and the lowest single window about 12 Hz; camera/encoding load also makes the sync rate fluctuate. These are measured values for data synchronization; the actual WebGL submission frame rate still stays at about 59 fps -- which is exactly why the HUD shows "sync xx Hz" and "interface refresh fps" separately. In a 10 s comparison of the old build under the same side-by-side recording layout, the HUD fluctuated widely between 28-72 (mean about 52.6, but in earlier real full-stack recordings it repeatedly fell to 4-20), and that old number was only the JSON polling completion rate, not the render frame rate. All values above are actual counts, not CSS/tween animation or hard-coded FPS.

## Reliability audit

`tools/reliability_audit.py` runs the full pick/place matrix, quantifies three classes of problems frame by frame and gives threshold verdicts:

| Metric               | How it is measured                                                                                                                                                                      | Measured                                                                              |
| -------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------- |
| **Mesh penetration** | Deepest penetration of hand mesh vertices into the object body (geometric test, per mesh vertex)                                                                                        | **1.0-1.6 mm** (peak at the moment the fingers close, about 1 mm after a stable grip) |
| **Jitter**           | (1) command jump between adjacent control periods (2) joint velocity when "it should be stationary" (3) number of velocity sign reversals while it should be stationary                 | 0.012 / median 0.02, occasional 0.13 / 0-1 times                                      |
| **Floating pickup**  | Actual gap from the hand mesh to the object surface when the grip is established (negative = pressed in); number of frames where the object is not grasped yet is >6 cm above the table | -1 to +1 mm / 0                                                                       |
| Arm through table    | Depth of the arm collision bodies into the tabletop                                                                                                                                     | 0-0.5 mm                                                                              |
| Grasp contacts       | Number of hand-object contact points when the grip is established                                                                                                                       | 3-17                                                                                  |
| Placement point      | Horizontal error from the place-zone centre                                                                                                                                             | **1.1-2.1 cm** (residual after closed-loop alignment)                                 |
| Post-placement pose  | Whether the object still stands (tilt < 15 deg)                                                                                                                                         | **9/9 standing** (0.0 deg)                                                            |

Thresholds: penetration depth >2 mm, command jump >0.02 rad, qvel jump >0.5, jitter count >4, palm-cavity deviation >3 mm, arm through table >3 mm are judged as failing. A non-zero exit code means some metric exceeded a threshold.

> On the penetration threshold: the fingertip clamping force is now about 2.5 N, and contact is a MuJoCo soft spring (stiffness follows m_eff/timeconst^2); the fingertip mesh itself presses in by an order of ~1 mm -- on the real robot this corresponds to the rubber fingertip pad being compressed. So the criterion is **depth >2 mm** (that is no longer pad deformation but a rigid phalanx entering the object), and the vertex count is for reference only: at the same 1 mm, a tangential graze brings thousands of vertices, a head-on press only a few hundred.

> `0.0.0.0` is for server listening only; clients must use the server's actual IP. Before a public deployment add authentication, HTTPS and control permission checks.
