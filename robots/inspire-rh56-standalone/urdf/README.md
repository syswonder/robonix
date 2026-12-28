# urdf

Standalone Inspire Robots RH56DFX right-hand model with full STL mesh geometry, served by `robonix-soma` at `robonix/system/soma/get_urdf`. Referenced by `../soma.yaml` (`urdf.path: ./urdf/inspire_rh56_right.urdf`, `urdf.root_link: hand_base_link`).

## What's here

- `inspire_rh56_right.urdf` — `<robot name="inspire_rh56_right">`, rooted at `hand_base_link`. 35 links, 34 joints: 6 actuated revolute joints, 6 mimic revolute joints (distal finger links + thumb 3/4), 22 fixed joints.
- `../config/assets.yaml` + `../scripts/fetch_meshes.sh` — Robonix Hub asset pointer and fetcher for the STL meshes.
- `meshes/right/visual/*.STL` and `meshes/right/collision/*.STL` — 35 visual and 35 collision meshes (meters), referenced by URDF-local relative paths (`meshes/right/...`) so Soma can index and serve them under `/api/vitals/urdf-assets/...`. They are fetched from Robonix Hub into this gitignored directory; total payload ≈ 25 MB.

### Meshes (Robonix Hub)

The STL meshes are not committed to the main repository. `inspire_rh56_right.urdf` is the lightweight text kept in-tree; its `<mesh filename="meshes/...">` paths resolve once the meshes are fetched. The upload archive `inspire-rh56-standalone-meshes-v1.zip` is published as the Robonix Hub asset `inspire-rh56-standalone-meshes` (kind `robot_mesh`, version `v1`, robot `inspire-rh56-standalone`, license `MIT`); its root contains `asset_manifest.yaml` and the 70 STL files live under `urdf/meshes/`. `../config/assets.yaml` holds the public Hub download `url` and `sha256` (empty until the asset is uploaded and approved). Fetch and unpack them with:

```bash
bash robots/inspire-rh56-standalone/scripts/fetch_meshes.sh
```

The script reads `url` and `sha256` from `../config/assets.yaml` (and prints the upload instructions while they are empty), caches the zip under `${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip`, verifies its SHA-256, rejects unsafe archive paths, and unpacks `urdf/meshes/` into this directory (idempotent). Missing meshes do not block URDF parsing or `rbnx build`.

### Source and attribution

The URDF and STL meshes are adapted from [`ookkshirsagar/rh56dfx_description`](https://github.com/ookkshirsagar/rh56dfx_description) (MIT; full notice in [`../THIRD_PARTY_NOTICES.md`](../THIRD_PARTY_NOTICES.md)). Its meshes and kinematic parameters are derived from Inspire Robotics RH56DFX CAD / hardware documentation (the STL files remain subject to Inspire Robotics' terms of use).

Adaptations made for this deployment:

- the upstream optional 2-DOF wrist (`wrist_base_link` / `wrist_yaw` / `hand_base_joint`) was removed — this Robonix body drives the 6 hand axes only; `hand_base_link` (upstream `hand_base`) is the root;
- the six actuated joints/links were renamed to the names used by the `inspire_hand` primitive and `../soma.yaml` (see table below);
- `package://` mesh URIs were rewritten to URDF-local relative paths and collision `<material>` tags were stripped; visual meshes use one shared grey material;
- mesh files not referenced by this URDF (left hand, wrist, csv/config) are not vendored.

The six actuated joint names, axis semantics (`0` = open, upper limit = flexed) and `../soma.yaml` bindings match the `inspire_hand` primitive.

## Joint tree

Six actuators; there is no wrist, forearm or arm above the palm.

| Joint            | Type     | Parent → child                       | Limit (rad)     | Notes                                             |
| ---------------- | -------- | ------------------------------------ | --------------- | ------------------------------------------------- |
| `thumb_rotate`   | revolute | `hand_base_link` → `thumb_base_link` | `[0, 1.310384]` | thumb opposition (upstream `thumb_1_joint`)       |
| `thumb_bend`     | revolute | `thumb_base_link` → `thumb_link`     | `[0, 0.523477]` | proximal thumb flexion (upstream `thumb_2_joint`) |
| `thumb_3_joint`  | revolute | `thumb_link` → `thumb_3`             | `[0, 0.606844]` | mimic `thumb_bend` × 1.1425                       |
| `thumb_4_joint`  | revolute | `thumb_3` → `thumb_4`                | `[0, 0.430866]` | mimic `thumb_3_joint` × 0.7508                    |
| `index_bend`     | revolute | `hand_base_link` → `index_link`      | `[0, 1.344277]` | upstream `index_1_joint`                          |
| `index_2_joint`  | revolute | `index_link` → `index_2`             | `[0, 1.59562]`  | mimic `index_bend` × 1.1169, offset −0.15         |
| `middle_bend`    | revolute | `hand_base_link` → `middle_link`     | `[0, 1.344277]` | upstream `middle_1_joint`                         |
| `middle_2_joint` | revolute | `middle_link` → `middle_2`           | `[0, 1.59562]`  | mimic `middle_bend` × 1.1169, offset −0.15        |
| `ring_bend`      | revolute | `hand_base_link` → `ring_link`       | `[0, 1.344277]` | upstream `ring_1_joint`                           |
| `ring_2_joint`   | revolute | `ring_link` → `ring_2`               | `[0, 1.59562]`  | mimic `ring_bend` × 1.1169, offset −0.15          |
| `pinky_bend`     | revolute | `hand_base_link` → `pinky_link`      | `[0, 1.344277]` | upstream `little_1_joint`                         |
| `little_2_joint` | revolute | `pinky_link` → `little_2`            | `[0, 1.59562]`  | mimic `pinky_bend` × 1.1169, offset −0.15         |

The 12 revolute joints match the hardware's 12 mechanical joints on 6 motors: one motor per finger, with the distal joints coupled mechanically via `<mimic>` (rendered automatically by the client's URDF loader). All other links (`palm_link`, rubber pads, fingertips) hang off via fixed joints.

These URDF limits come from the upstream CAD-derived model. The wire contract is normalized to **[0, 1]** per axis (`0` = extended/open, `1` = flexed/closed for `bend`; `0` = neutral, `1` = full opposition for `thumb_rotate`). The raw firmware `ANGLE_SET` conversion (0 = fully flexed, 1000 = fully open) — and the per-body calibrated endpoints (`axis_angle_ranges`) — lives inside the primitive package, not here. If per-body soft limits differ from the CAD travel, set `axis_angle_ranges` on the primitive; the URDF is for body visualization / frame binding.

## Keeping this in sync

The six actuated joint names must match, byte for byte, the axis names the primitive reports through `robonix/primitive/hand/info`, and the `robot.components` entries in `../soma.yaml`:

```
thumb_bend  thumb_rotate  index_bend  middle_bend  ring_bend  pinky_bend
```

`hand/info` returns the axes in this order (thumb bend, thumb rotate, index, middle, ring, pinky), which is also the index order expected by the generic `hand_gesture` skill's 6-axis dance vector.

If a joint is renamed here, update `../soma.yaml` and the primitive together — soma serves whatever bytes live at `urdf.path`, so a mismatch surfaces as a pilot-visible naming inconsistency, not a load error.

Mesh paths must stay relative and inside `urdf/` (Soma indexes only `<mesh>`/`<texture>` filenames that resolve below the URDF directory; URIs like `package://`, absolute paths or `..` are not served). The Soma URDF response size cap is 32 MB and the client fetch timeout is 15 s; currently the assets are ≈ 25 MB, so keep an eye on this if meshes are added.

## Left hand / other bodies

Upstream ships mirrored left-hand meshes + xacro (`side:=left`), but only the right-hand variant is packaged in this deployment's mesh asset. The RH56 protocol is the same for left and right hands; the thumb rotation direction may differ per unit/side. If a left-hand body is deployed, either package the left meshes/URDF or adjust `axis_angle_ranges` in the primitive config (swap the two raw ANGLE endpoints for `thumb_rotate`, and limit travel if desired) instead of editing the axis names.
