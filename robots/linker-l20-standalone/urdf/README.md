# urdf

Standalone LinkerHand L20 right-hand model with full STL mesh geometry, served by `robonix-soma` at `robonix/system/soma/get_urdf`. Referenced by `../soma.yaml` (`urdf.path: ./urdf/linkerhand_l20_right.urdf`, `urdf.root_link: hand_base_link`).

## What's here

- `linkerhand_l20_right.urdf` — `<robot name="linkerhand_l20_right">`, rooted at `hand_base_link`. 22 links, 21 joints: 16 actuated revolute joints, 5 mimic revolute joints (each finger's `*_dip` coupled to its `*_tip` / thumb `thumb_tip`).
- `../config/assets.yaml` + `../scripts/fetch_meshes.sh` — Robonix Hub asset pointer and fetcher for the STL meshes.
- `meshes/*.STL` — 22 visual/collision meshes (meters), referenced by URDF-local relative paths (`meshes/...`) so Soma can index and serve them under `/api/vitals/urdf-assets/...`. They are fetched from Robonix Hub into this gitignored directory; total payload ≈ 16 MB.

### Meshes (Robonix Hub)

The STL meshes are not committed to the main repository. `linkerhand_l20_right.urdf` is the lightweight text kept in-tree; its `<mesh filename="meshes/...">` paths resolve once the meshes are fetched. The upload archive `linker-l20-standalone-meshes-v1.zip` is published as the Robonix Hub asset `linker-l20-standalone-meshes` (kind `robot_mesh`, version `v1`, robot `linker-l20-standalone`, license `Apache-2.0`); its root contains `asset_manifest.yaml` and the 22 STL files live under `urdf/meshes/`. `../config/assets.yaml` holds the public Hub download `url` and `sha256` (the `sha256` is precomputed from the generated archive; the `url` stays empty until the asset is uploaded and approved). Fetch and unpack them with:

```bash
bash robots/linker-l20-standalone/scripts/fetch_meshes.sh
```

The script reads `url` and `sha256` from `../config/assets.yaml` (and prints the upload instructions while they are empty), caches the zip under `${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip`, verifies its SHA-256, rejects unsafe archive paths, and unpacks `urdf/meshes/` into this directory (idempotent). Missing meshes do not block URDF parsing or `rbnx build`.

### Source and attribution

The URDF and STL meshes are adapted from [`linker-bot/linkerhand-urdf`](https://github.com/linker-bot/linkerhand-urdf) (Apache-2.0; full notice in [`../THIRD_PARTY_NOTICES.md`](../THIRD_PARTY_NOTICES.md)), path `L20/right/linkerhand_l20_right.urdf` and `L20/right/meshes/*.STL`.

Adaptations made for this deployment:

- the base link was renamed `base_link` → `hand_base_link`;
- every actuated joint and its child link were renamed to the axis names reported by the `l20_hand` primitive through `robonix/primitive/hand/info`, so joint names and link names are byte-identical to those axis names (see mapping below);
- mimic joint names (`*_dip`) were kept and their `<mimic joint="...">` targets updated to the renamed parent joints;
- a provenance header comment was added; mesh references remain the upstream URDF-local relative paths (`meshes/*.STL`);
- mesh files not referenced by this URDF (left hand, other hand models, icons) are not vendored.

The sixteen actuated joint names, axis semantics (`0` = open/extended, `1` = flexed) and `../soma.yaml` bindings match the `l20_hand` primitive.

## Joint tree

Sixteen actuators across five fingers; there is no wrist, forearm or arm above the palm. Each finger's `abd`/`root`/`tip` chains and the thumb's `rotation`/`roll`/`root`/`tip` chain branch from `hand_base_link`. Thumb: `hand_base_link → thumb_rotation → thumb_roll → thumb_root → thumb_tip → thumb_dip`. Each finger (index, middle, ring, pinky): `hand_base_link → <finger>_abd → <finger>_root → <finger>_tip → <finger>_dip`.

| Joint            | Type     | Parent → child                      | Limit (rad)     | Notes                                                |
| ---------------- | -------- | ----------------------------------- | --------------- | ---------------------------------------------------- |
| `thumb_rotation` | revolute | `hand_base_link` → `thumb_rotation` | `[0, 1.4]`      | thumb CMC yaw/opposition (upstream `thumb_rotation`) |
| `thumb_roll`     | revolute | `thumb_rotation` → `thumb_roll`     | `[0, 1.22]`     | thumb CMC roll (upstream `thumb_roll`)               |
| `thumb_root`     | revolute | `thumb_roll` → `thumb_root`         | `[0, 0.79]`     | thumb CMC pitch (upstream `thumb_root`)              |
| `thumb_tip`      | revolute | `thumb_root` → `thumb_tip`          | `[0, 1.05]`     | thumb MCP flexion (upstream `thumb_tip`)             |
| `thumb_dip`      | revolute | `thumb_tip` → `thumb_dip`           | `[0, 1.22]`     | mimic `thumb_tip` × 1.1619                           |
| `index_abd`      | revolute | `hand_base_link` → `index_abd`      | `[-0.17, 0.17]` | index MCP abduction (upstream `index_abd`)           |
| `index_root`     | revolute | `index_abd` → `index_root`          | `[0, 1.4]`      | index MCP flexion (upstream `index_root`)            |
| `index_tip`      | revolute | `index_root` → `index_tip`          | `[0, 1.57]`     | index PIP flexion (upstream `index_tip`)             |
| `index_dip`      | revolute | `index_tip` → `index_dip`           | `[0, 1.4]`      | mimic `index_tip` × 0.8917                           |
| `middle_abd`     | revolute | `hand_base_link` → `middle_abd`     | `[-0.17, 0.17]` | middle MCP abduction (upstream `middle_abd`)         |
| `middle_root`    | revolute | `middle_abd` → `middle_root`        | `[0, 1.4]`      | middle MCP flexion (upstream `middle_root`)          |
| `middle_tip`     | revolute | `middle_root` → `middle_tip`        | `[0, 1.57]`     | middle PIP flexion (upstream `middle_tip`)           |
| `middle_dip`     | revolute | `middle_tip` → `middle_dip`         | `[0, 1.4]`      | mimic `middle_tip` × 0.8917                          |
| `ring_abd`       | revolute | `hand_base_link` → `ring_abd`       | `[-0.17, 0.17]` | ring MCP abduction (upstream `ring_abd`)             |
| `ring_root`      | revolute | `ring_abd` → `ring_root`            | `[0, 1.4]`      | ring MCP flexion (upstream `ring_root`)              |
| `ring_tip`       | revolute | `ring_root` → `ring_tip`            | `[0, 1.57]`     | ring PIP flexion (upstream `ring_tip`)               |
| `ring_dip`       | revolute | `ring_tip` → `ring_dip`             | `[0, 1.4]`      | mimic `ring_tip` × 0.8917                            |
| `pinky_abd`      | revolute | `hand_base_link` → `pinky_abd`      | `[-0.17, 0.17]` | pinky MCP abduction (upstream `pinky_abd`)           |
| `pinky_root`     | revolute | `pinky_abd` → `pinky_root`          | `[0, 1.4]`      | pinky MCP flexion (upstream `pinky_root`)            |
| `pinky_tip`      | revolute | `pinky_root` → `pinky_tip`          | `[0, 1.57]`     | pinky PIP flexion (upstream `pinky_tip`)             |
| `pinky_dip`      | revolute | `pinky_tip` → `pinky_dip`           | `[0, 1.4]`      | mimic `pinky_tip` × 0.8917                           |

The 21 revolute joints (16 actuated + 5 mimic) match the hardware's kinematic chain on 16 motors: the five DIP joints are mechanically coupled via `<mimic>` (rendered automatically by the client's URDF loader).

These URDF `<limit>` tags come from the upstream CAD-derived model and are required for URDF joint parsing; they are not a safety envelope. Per-body soft travel limits, polarity and speed/torque ceilings live in the primitive package (`protocol.INVERTED_AXES`, `config.spec` `speed`/`torque`) and this deployment's manifest config, not in the URDF. The wire contract is normalized to **[0, 1]** per axis (`0` = extended/open, `1` = flexed/closed for `bend`; `0` = neutral, `1` = full opposition for `oppose`; sway `0` = toward pinky, `1` = toward thumb).

## Keeping this in sync

The sixteen actuated joint names (and their identically named child links) must match, byte for byte, the axis names the primitive reports through `robonix/primitive/hand/info`, and the `robot.components` entries in `../soma.yaml`:

```
thumb_rotation thumb_roll thumb_root thumb_tip
index_abd index_root index_tip
middle_abd middle_root middle_tip
ring_abd ring_root ring_tip
pinky_abd pinky_root pinky_tip
```

`hand/info` returns the axes in this order, which is also the index order used by the primitive's `speed`/`torque` config lists.

If a joint is renamed here, update `../soma.yaml` and the primitive together — soma serves whatever bytes live at `urdf.path`, so a mismatch surfaces as a pilot-visible naming inconsistency, not a load error.

Mesh paths must stay relative and inside `urdf/` (Soma indexes only `<mesh>`/`<texture>` filenames that resolve below the URDF directory; URIs like `package://`, absolute paths or `..` are not served). The Soma URDF response size cap is 32 MB and the client fetch timeout is 15 s; currently the assets are ≈ 16 MB, so keep an eye on this if meshes are added.

## Left hand / other bodies

Upstream ships a mirrored left-hand URDF and meshes (`L20/left/...`), but only the right-hand variant is packaged in this deployment's mesh asset. The `l20_hand` primitive can be opened with `side: left` using the same axis names (it logs a polarity warning until left-hand polarity is calibrated on hardware); if a left-hand body is deployed, package the left meshes/URDF (or mirror the right ones) and flip `side` in the manifest rather than editing the axis names.
