# Upstream sources and licenses (UPSTREAM)

The model data used by this deployment comes from the upstream projects below. The per-file provenance and change list is in [`piper_linker_sim/PROVENANCE.md`](piper_linker_sim/PROVENANCE.md). This file records the **reproducible upstream coordinates (commits), the licenses, and which files are packaged into the Robonix Hub asset**.

The large meshes are not tracked in the main repository. They are published as the immutable Hub `sim_scene` asset `agilex-piper-o6-mujoco-scene` `v1` (archive `agilex-piper-o6-mujoco-scene-v1.zip`, 12.70 MiB, SHA-256 `5b18926656589a6cca7ef5af8bcc2bce5ad88975e6675512b08cc47d1cb4e49d`). [`scripts/fetch-assets.sh`](scripts/fetch-assets.sh) downloads and verifies it, then `rbnx-build/assets/mujoco/` contains the logical `piper/` and `linkerhand_o6_right/` model directories plus the canonical tracked XML overlaid from git. Paths below describe that logical model tree.

This project's own code is licensed under **MulanPSL-2.0**; the license text is the main repository's root [`LICENSE`](../../../../LICENSE). The standalone source repository's duplicate root `LICENSE` was intentionally not migrated.

______________________________________________________________________

## 1. AgileX Piper arm

| Item     | Value                                                                                                                                                                    |
| -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Upstream | https://github.com/agilexrobotics/agx_arm_sim                                                                                                                            |
| Commit   | `f8cd8b147c75d59e14f90fb0646770eefa268ed0` (2026-07-29, "update mujoco model")                                                                                           |
| License  | **MIT** - declared in upstream `README.md` section License; the upstream repository has **no LICENSE file** (the root of that commit was checked through the GitHub API) |

Meshes in the Hub MuJoCo bundle (paths under `rbnx-build/assets/mujoco/` after extraction); the small XML is overlaid from git:

| File                                                   | Notes                                                                                                                                                                                                                                                                                                                                                         |
| ------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `piper/*.stl` `*.obj` (84 upstream meshes)             | **Unmodified, byte-for-byte identical** - 84/84 passed `cmp` against upstream `agx_arm_sim/mujoco/agilex_arm/agilex_piper/assets/`                                                                                                                                                                                                                            |
| `piper/piper.xml` (tracked in git, not in the archive) | **Modified** - differs from upstream by 173 lines: removed the link7/link8 two-finger gripper (including joint7/8 and its actuators) and fitted the LinkerHand O6 instead, switched the link6 collision mesh to `link6_trimmed.stl`, trimmed the `home` keyframe from 8 to 6 dimensions, and changed the spotlight target from `link8` to `rh_hand_base_link` |

The same `piper_linker_sim/piper/` directory also holds two project-generated meshes that are not upstream files: `adapter.stl` (converted from the adapter CAD, see section 3) and `link6_trimmed.stl` (a trimmed version of upstream `link6.stl`, see `piper_linker_sim/PROVENANCE.md` section 2).

License text: [`LICENSES/AgileX-MIT.txt`](LICENSES/AgileX-MIT.txt)

> WARNING: **Attribution to be confirmed.** Upstream only wrote "MIT License" with no copyright line. The copyright line in `LICENSES/AgileX-MIT.txt` is taken from AgileX's [`agilexrobotics/piper_sdk`](https://github.com/agilexrobotics/piper_sdk) LICENSE from the same vendor (`Copyright (c) 2024 Agilex Robotice Co., Ltd.`). For authoritative attribution, confirm with AgileX.

## 2. LinkerHand O6 dexterous hand (right)

| Item     | Value                                                                                   |
| -------- | --------------------------------------------------------------------------------------- |
| Upstream | https://github.com/linker-bot/linkerhand-urdf                                           |
| Commit   | `075cc7d42cc1e756bdcbece0fc069a0779fc5237` (2026-08-06, "Rename O30i directory to O30") |
| License  | **Apache-2.0** - upstream ships a LICENSE file                                          |

Meshes in the Hub MuJoCo bundle (paths under `rbnx-build/assets/mujoco/` after extraction); the small XML is overlaid from git:

| File                                                                               | Notes                                                                                                                                                                                                           |
| ---------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `linkerhand_o6_right/meshes/*.STL` (12 files)                                      | **Unmodified, byte-for-byte identical** - 12/12 passed `cmp` against upstream `O6/right/meshes/`                                                                                                                |
| `linkerhand_o6_right/linkerhand_o6_right.xml` (tracked in git, not in the archive) | **Converted and generated** from upstream `O6/right/linkerhand_o6_right.urdf` by a tool of this project; all values are taken from the URDF. The converter `piper_linker_sim/tools/urdf_to_mjcf.py` is retained |

License text: [`LICENSES/LinkerHand-Apache-2.0.txt`](LICENSES/LinkerHand-Apache-2.0.txt)

## 3. Arm-hand adapter (CAD)

The dexterous-hand adapter STEP file (provided by the project side in the root of the standalone source repository) was converted to `piper_linker_sim/piper/adapter.stl`, which `piper_linker_sim/piper/piper.xml` references as `adapter.stl`. Copyright belongs to the provider; it is distributed under this project's license.

## 4. MuJoCo

`mujoco>=3.12.0` is used as a pip dependency (see `pyproject.toml` and `uv.lock`). **This deployment distributes no MuJoCo source code**; MuJoCo itself is Apache-2.0.

## 5. Directories not distributed with this deployment

The following were excluded by `.gitignore` in the standalone source repository and existed only in the local working directory. **None of them belong to this migration or its distribution:**

| Directory / file                                                       | Reason                                                                                                                                                                                             |
| ---------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `agx_arm_sim/`                                                         | Upstream git clone. The meshes actually referenced by the models were copied into `piper_linker_sim/piper/`; not needed at runtime                                                                 |
| `linkerhand-urdf/`                                                     | Upstream git clone. The hand meshes were copied into `piper_linker_sim/linkerhand_o6_right/meshes/`                                                                                                |
| `piper_linker_sim.bak/`                                                | Stale full-directory snapshot from 2026-09-17                                                                                                                                                      |
| `piper_linker_sim/assets/`, `piper_linker_sim/piper/assets/`           | Redundant copies of the 84 meshes each, **referenced by no MJCF** (`piper_linker_sim/PROVENANCE.md` section 6 marks them removable)                                                                |
| `reference/` (source repository path `piper_linker_deploy/reference/`) | Copy of the third-party reference package; its upstream license and attribution were never settled, so it was not distributed                                                                      |
| `media/`, `demo.mp4`, `*.mp4`                                          | Demo material not referenced by any document                                                                                                                                                       |
| `deliverables/`                                                        | Demo recordings, their final frame and the 2026-12-18 re-test report. They remain in the standalone source repository and are not part of this migration; only `assets/robot.jpg` is retained here |

## 6. Combined URDF (canonical location, not regenerated here)

The deployment under `deploy/mujoco` no longer carries a local `urdf/` directory or `urdf/make_urdf.py`. In the standalone source repository, `piper_linker_deploy/urdf/make_urdf.py` generated `piper_linker_deploy/urdf/piper_linker_o6_right.urdf` from upstream sources. That duplicate combined URDF and its generator were intentionally removed in migration and are **not part of this deployment**.

The canonical combined URDF now lives at [`../../urdf/roboarm.urdf`](../../urdf/roboarm.urdf) relative to the deployment root (`robots/agilex-piper-o6/urdf/roboarm.urdf`). Its model package, provenance commit and licensing are documented in [`../../urdf/README.md`](../../urdf/README.md). `soma.yaml` points `urdf.path` at `../../urdf/roboarm.urdf`, and the shared `primitives/description/robot_description` primitive publishes it as the TF tree. No URDF regeneration step is provided or needed here.
