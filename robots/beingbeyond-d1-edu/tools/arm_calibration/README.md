# arm_calibration — D1 EDU hand-eye calibration

_[Chinese](./README_zh.md)_

Bench calibration toolchain for the D1 EDU head-arm and left-eye camera: collect click points against a chessboard, fit the camera→base homography, and validate by click-to-hover. The modules are the same files the grasp skill vendors under `skills/cube_grasp/core/` (kept as a synced snapshot; change both copies together).

| File                   | Role                                                                                                  |
| ---------------------- | ----------------------------------------------------------------------------------------------------- |
| `calibrate_handeye.py` | CLI/GUI entry: `live` (collect), `fit`, `project`, `validate`, plus `check-sdk` / `check-preparation` |
| `geometry.py`          | npz save/load, homography fitting, projection, region checks                                          |
| `camera.py`            | left-eye capture from the stereo camera                                                               |
| `edu_arm.py`           | EDU SDK adapter: state checks, head/arm motion, session limits, home-and-close                        |
| `preparation.py`       | EDU numeric IK, lift/wrist preparation path pre-check                                                 |
| `offline_pixel_map.py` | offline pixel→base mapping checks                                                                     |
| `test_click_goto.py`   | standalone click-to-hover validation                                                                  |

## Usage

The tools need a Python 3.10 environment with the BeingBeyond D1 EDU SDK, numpy, scipy and opencv. The head-arm primitive's build environment has all of them:

```bash
bash build.sh                                    # builds every package, the head-arm primitive included
export D1_ARM_DEVICE=/dev/serial/by-id/...       # head-arm serial device, verified on site
export D1_CAMERA_DEVICE=/dev/v4l/by-id/...       # left-eye camera device, verified on site
PY=primitives/head_arm/rbnx-build/venv/bin/python
cd tools/arm_calibration
$PY -B calibrate_handeye.py live                 # collect points (operator GUI)
$PY -B calibrate_handeye.py fit <samples.json>   # fit and save a new npz
```

The device paths are read from `D1_ARM_DEVICE` / `D1_CAMERA_DEVICE`; `--device` and `--camera` override them on the command line, and a live run refuses to start when a path is given neither way. `test_click_goto.py` takes the same defaults.

`live` starts with the Example-2 posture, moves the head by keys (I/K/J/L, 2°), locks the view, and saves click points with `space`; `C` fits and saves a new timestamped npz (never overwrites). Session range, tolerances and safety notes are in the workspace docs; moving commands require on-site authorization and safety measures — this is a **motion-capable** tool.

## Outputs and where they go

`fit` writes `handeye_calib.<timestamp>.npz` plus a raw samples file and a `*.head.json` beside it. The deployed grasp skill does **not** read files from this directory: it loads the calibration shipped in the skill package (`skills/cube_grasp/models/`) and fingerprints it against the alignment and hand-pose records. After a re-calibration, update the skill package `models/` per its README (replace npz + head.json, re-record the two json records on this robot) — three files are fingerprint-bound.

The fitted plane is whatever surface the points were collected on; the homography only holds for that plane. Remounting the camera or changing the table invalidates the calibration.

## License

MulanPSL-2.0
