# Piper + LinkerHand O6 right-hand description

This directory owns the combined kinematic model for the AgileX Piper
(gripper removed), a 17.5 mm coaxial adapter, and the LinkerHand O6 right
dexterous hand. It is a model package only: it does not start a second robot
description publisher. Deployments publish this URDF through the shared
`primitives/description/robot_description` primitive.

## Model

`roboarm.urdf` has one root (`base_link`), 19 links and 18 joints. The first
six revolute joints are the Piper arm. `rh_adapter_joint` fixes the hand base
to `link6` at `z=+0.0175 m` without rotation. The remaining 11 revolute
joints describe the O6 thumb, metacarpal and finger chains on the right hand.

The URDF keeps the generated link geometry, inertial values, joint origins,
axes and limits from the source model. Mesh filenames were changed from
`package://roboarm_description/meshes/...` to paths relative to this
directory so the model is self-contained. No publisher scripts, generator,
upstream source URDFs, or system package metadata from the source repository
are included.

## Mesh assets

All 20 STL files are referenced by `roboarm.urdf` (both visual and collision
geometry). They are retained because robot description consumers may load
the referenced mesh files.

| Path | Files | Bytes | Source |
| --- | ---: | ---: | --- |
| `meshes/piper/` | 8 | 8,507,772 | AgileX Piper description, including `adapter.stl` made for this assembly |
| `meshes/hand/` | 12 | 14,120,508 | LinkerHand O6 right-hand description |

The model was migrated from
[`primitive-agilex-piper_with_linkerhand-description-rbnx`](https://github.com/syswonder/primitive-agilex-piper_with_linkerhand-description-rbnx)
at commit `6cd930a7b96bd74a2c788189f8ab7eaa5adcf53e`. The source repository
declares MulanPSL-2.0 for the package and identifies the meshes and source
URDFs as vendored from the AgileX `piper_description` and LinkerHand O6 URDF
packages. Those upstream assets remain subject to their respective upstream
terms. The source package's MulanPSL-2.0 license text is retained in
`LICENSE`.
