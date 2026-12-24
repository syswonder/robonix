# urdf

Standalone LinkerHand O6 right-hand model, served by `robonix-soma` at `robonix/system/soma/get_urdf`. Referenced by `../soma.yaml` (`urdf.path: ./urdf/linkerhand_o6_right.urdf`, `urdf.root_link: hand_base_link`).

## What's here

- `linkerhand_o6_right.urdf` — `<robot name="linkerhand_o6_right">`, rooted at `hand_base_link`. 17 links, 16 joints: 6 actuated `revolute`, 5 `mimic` (distal), 5 `fixed` (fingertip frames).
- `meshes/right_hand/*.STL` — the 12 meshes the URDF references, by relative `package://`-free paths so soma can serve the tree as-is.

The vendor ships no O6 URDF in either its Python or ROS2 SDK, so this file is derived: the arm, head and base links of the whole-body URDF it came from were dropped and `hand_base_link` promoted to the root.

## Joint tree

Six actuators. Every finger hangs directly off `hand_base_link` — there is no wrist, forearm or arm above it.

| Joint              | Type     | Parent → child                                  | Limit / mimic                  |
| ------------------ | -------- | ----------------------------------------------- | ------------------------------ |
| `thumb_cmc_yaw`    | revolute | `hand_base_link` → `thumb_metacarpals_base2`    | `[0, 1.54]` rad                |
| `thumb_cmc_pitch`  | revolute | `thumb_metacarpals_base2` → `thumb_metacarpals` | `[0, 0.52]` rad                |
| `thumb_ip`         | revolute | `thumb_metacarpals` → `thumb_distal`            | mimic `thumb_cmc_pitch` ×1.83  |
| `index_mcp_pitch`  | revolute | `hand_base_link` → `index_proximal`             | `[0, 1.57]` rad                |
| `index_dip`        | revolute | `index_proximal` → `index_distal`               | mimic `index_mcp_pitch` ×0.89  |
| `middle_mcp_pitch` | revolute | `hand_base_link` → `middle_proximal`            | `[0, 1.57]` rad                |
| `middle_dip`       | revolute | `middle_proximal` → `middle_distal`             | mimic `middle_mcp_pitch` ×0.89 |
| `ring_mcp_pitch`   | revolute | `hand_base_link` → `ring_proximal`              | `[0, 1.57]` rad                |
| `ring_dip`         | revolute | `ring_proximal` → `ring_distal`                 | mimic `ring_mcp_pitch` ×0.89   |
| `pinky_mcp_pitch`  | revolute | `hand_base_link` → `pinky_proximal`             | `[0, 1.57]` rad                |
| `pinky_dip`        | revolute | `pinky_proximal` → `pinky_distal`               | mimic `pinky_mcp_pitch` ×0.89  |

Plus five `fixed` joints (`<finger>_tip_joint`) carrying `<finger>_tip` frames off each distal link, for contact-point lookups.

The five `mimic` joints are **not separately commandable** — each distal link follows its proximal joint mechanically, in the hardware. Only the six revolute joints above map to real actuators.

## Frame conventions

- `hand_base_link` — the root, and the only mount frame. `../soma.yaml`'s `tree:` anchors the single `hand` body part here (`base_frame: hand_base_link`), and its footprint is this link's own static hull, not a drivable base.
- URDF joint limits are in **radians**; the contracts on the wire are normalized to **[0, 1]** per axis (`0` = open, `1` = closed). The conversion to the firmware's raw 0–255 units — and the inverted polarity of its position values — happens inside the primitive package, not here.

## Keeping this in sync

The six actuated joint names must match, byte for byte, the axis names the primitive reports through `robonix/primitive/hand/info`, and the `joints:` list in `../soma.yaml`:

```
thumb_cmc_pitch  thumb_cmc_yaw  index_mcp_pitch
middle_mcp_pitch  ring_mcp_pitch  pinky_mcp_pitch
```

That list is the SDK's `DexHand.joint_names` order, which is also the order `hand/info` reports and the order `../soma.yaml` uses. This file declares `thumb_cmc_yaw` before `thumb_cmc_pitch` instead — URDF declaration order is just tree order and carries no wire meaning, and consumers read the axis order from `hand/info` at activation rather than assuming it.

If a joint is renamed here, update `../soma.yaml` and the primitive together — soma serves whatever bytes live at `urdf.path`, so a mismatch surfaces as a pilot-visible naming inconsistency, not a load error.

## Left hand

Only the right hand is vendored. A left-hand deployment (`hand_type: left`, CAN id `0x28` — see `../robonix_manifest.yaml`) works at the contract level without a URDF change, but the model served to pilot would still be the right hand. Mirroring the meshes is not done here.
