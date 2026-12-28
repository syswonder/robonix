# Piper + LinkerHand O6 right-hand description

This directory owns the combined kinematic model for the AgileX Piper (gripper removed), a 17.5 mm coaxial adapter, and the LinkerHand O6 right dexterous hand. It is a model package only: it does not start a second robot description publisher. Deployments publish this URDF through the shared `primitives/description/robot_description` primitive.

## Model

`roboarm.urdf` has one root (`base_link`), 19 links and 18 joints. The first six revolute joints are the Piper arm. `rh_adapter_joint` fixes the hand base to `link6` at `z=+0.0175 m` without rotation. The remaining 11 revolute joints describe the O6 thumb, metacarpal and finger chains on the right hand.

The URDF keeps the generated link geometry, inertial values, joint origins, axes and limits from the source model. Mesh filenames were changed from `package://roboarm_description/meshes/...` to paths relative to this directory so the model is self-contained. No publisher scripts, generator, upstream source URDFs, or system package metadata from the source repository are included.

## Mesh assets

`roboarm.urdf` is the canonical lightweight model text: its one root, 19 links, 18 joints and kinematic chain do not depend on mesh files being present, so URDF parsing, TF publication and joint control work from this repository alone. Motion planning is likewise kinematics-only; the missing mesh files only matter when a consumer also wants to render or check the detailed visual/collision geometry.

The 20 referenced STL files (21.58 MiB uncompressed) are hosted as an immutable Robonix Hub `robot_mesh` asset instead of being committed here:

| Asset                    | Kind / version      |                                           Files | Archive                                                                                                                         | SHA-256                                                            |
| ------------------------ | ------------------- | ----------------------------------------------: | ------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------ |
| `agilex-piper-o6-meshes` | `robot_mesh` / `v1` | 20 STL under `meshes/piper/` and `meshes/hand/` | [8.36 MiB zip](https://hub.robonix.cn/download/robot-assets/robot_mesh/agilex-piper-o6-meshes/v1/agilex-piper-o6-meshes-v1.zip) | `62f4917a1a1009f5d5ad026faa56672b42cc721cb81930a6fe62c5a5038e3af5` |

Fetch and verify the optional geometry with:

```bash
bash scripts/fetch-assets.sh
# assembled at rbnx-build/assets/urdf/ with roboarm.urdf and meshes/{piper,hand}/;
# override the download cache with ROBONIX_ASSETS_CACHE
```

The script pins the URL and SHA-256, extracts only a verified archive and overlays the tracked `roboarm.urdf` beside its relative `meshes/...` paths. `rbnx-build/assets/urdf/roboarm.urdf` is the ready-to-use assembled copy; this directory's `meshes/` path is intentionally not tracked.

The mesh data covers AgileX Piper description (8 STL, including `adapter.stl` made for this assembly) and LinkerHand O6 right-hand description (12 STL).

The model was migrated from [`primitive-agilex-piper_with_linkerhand-description-rbnx`](https://github.com/syswonder/primitive-agilex-piper_with_linkerhand-description-rbnx) at commit `6cd930a7b96bd74a2c788189f8ab7eaa5adcf53e`. The source repository declares MulanPSL-2.0 for the package and identifies the meshes and source URDFs as vendored from the AgileX `piper_description` and LinkerHand O6 URDF packages. Those upstream assets remain subject to their respective upstream terms. This project's license is the main repository's root [`LICENSE`](../../../LICENSE).
