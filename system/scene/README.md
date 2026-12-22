# `system/scene` — live semantic + geometric map

Robonix system service that maintains the **current best estimate** of what's in the robot's environment: per-`Object` records (stable id, fused pose, class, confidence, last_seen, point cloud), pairwise `Relation`s (`on` / `inside` / `near` / `reachable_by`), and a projected 2D occupancy grid from the mapping service. Exposes MCP tools that Pilot calls during RTDL planning/execution: queries (objects, regions, relations, robot context, navigation goals) and object edits (relabel, adjust geometry, delete, flush), and a self-contained 2D + 3D web viewer.

Scene maintains current environment state from observations. Memory services handle long-term recall; hardware services control the robot. Scene does not send robot commands.

The native annotation profile uses `OUTDOOR_SERVICE_PYTHON` for build and runtime when supplied by an outdoor deployment; otherwise it creates its own annotation venv.

For outdoor deployments, Scene loads the most recently saved sampled map at startup, using each map’s `updated` timestamp. Saved maps without recordings are fallbacks. It retries while providers start and stops selecting automatically after a successful load or a manual map selection; an active indoor selection is preserved.

Outdoor details show raw IMU yaw, the fused map heading, and the bearing from the current position to the executor's next tracking waypoint. Map angles use east 0° and north 90°; raw yaw uses the IMU frame. Waypoint bearings appear only during an active task with a fresh pose in the loaded map.

Outdoor tabs share the top status bar. A collapsible map overlay shows navigation activity, path blockage, the first blocked point, path update causes and counts, heading error, waypoint distance, route deviation, and time waiting for a path. Stale data and stairs sections with obstacle avoidance disabled are labelled.

## What's inside

```
system/scene/
├── README.md                    ← this file
├── package_manifest.yaml        Robonix package: scene MCP capabilities
├── docker/
│   ├── Dockerfile               ROS Humble + torch cu124 + CV stack
│   ├── requirements.txt         scene + concept-graphs deps
│   ├── _weights/                pre-fetched YOLO, MobileSAM + OpenCLIP weights
│   └── entrypoint.sh            container runtime setup, including Zenoh RMW config
├── scripts/
│   ├── build.sh                 rbnx codegen + docker build (+ weight pre-fetch)
│   └── start.sh                 docker run wrapper used by `rbnx boot`
├── scene_service/
│   ├── service.py               entrypoint: atlas register + asyncio + FastMCP
│   ├── mcp_tools.py             14 @mcp_contract handlers (thin wrappers)
│   ├── web.py                   2D + 3D web viewer (Starlette + three.js)
│   ├── state/                   ObjectRegistry, data assoc, snapshot
│   ├── scene_graph/             relations: fast geometric loop (reachable_by) + image-grounded VLM (image_relations.py) + store
│   ├── ingest/
│   │   ├── ros_subscribers.py   rclpy hub: /tf2 + topic slots (rgb/depth/lidar/...)
│   │   ├── capabilities.py      hardware probe → perception tier (metric/visual/geometric)
│   │   ├── perception_concept_graphs.py  ConceptGraphs backend (default)
│   │   ├── perception_dualmap.py         DualMap backend (perception.backend: dualmap)
│   │   └── perception_vlm.py    VLM fallback (no-depth deploys only)
```

## What it actually does

**Perception tier.** Which pipeline runs is decided at startup by `ingest/capabilities.py` from the wired hardware, and logged once (`perception plan: tier=… detector=… grounding=… inputs=[…]`):

- **metric** — RGB-D (+ intrinsics + pose) → ConceptGraphs below. Object-level 3D semantics, spatial relations, open-vocab queries.
- **visual** — RGB only → `perception_vlm.py`. Approximate depth remains model-estimated, but spatial objects are emitted only when camera intrinsics, pose, extrinsics, and their destination frame are all available.
- **geometric** — no camera (LiDAR / 2D SLAM only) → no detector. Occupancy-grid goal tools remain available once Scene has resolved the robot footprint from Soma; object/relation queries return empty.

The metric pipeline is ConceptGraphs-style per-frame perception with 4 stages:

1. **Detect.** YOLO-World v2 (open-vocab via CLIP text encoder) on the live RGB frame. Class list is a 55-entry indoor-office vocabulary; override at runtime via `SCENE_OPEN_VOCAB_CLASSES=cup,chair,...`.
2. **Segment.** MobileSAM, prompted with each YOLO bbox, produces a per-detection mask.
3. **Lift to 3D.** Mask-aware depth backprojection through pinhole intrinsics gives a per-detection point cloud in camera-optical frame. The intrinsics `K` come **only** from the atlas-resolved `primitive/camera/intrinsics` contract — the real per-deployment camera. There is no hardcoded-default fallback: guessing `K` scales every point by `fx/fy` and silently misplaces objects, so when no usable intrinsics are wired the detector *waits* (logs `waiting for camera intrinsics`) instead. The world transform comes from the robot's TF tree first: Scene asks for `T(world ← selected_camera_optical)` so the full URDF/static chain and SLAM's `map → odom` correction stay intact. Only when that TF lookup is unavailable does the compatibility path compose `T(world ← body)` from `service/map/pose` (or odom) with `T(body ← camera_optical)` from `primitive/camera/extrinsics`. The selected pose source determines `body`; the extrinsics parent must match that same frame. The world frame name is whatever `header.frame_id` the localizer publishes — never a hardcoded `"map"` once a sample exists.
4. **Match + merge.** The default `association=voxel_vote` scores shared voxel observations and label text similarity. With `association=cg`, visual features and voxel overlap feed the aggregate score instead. The `cg` path applies these gates:
   - **Distance gate** — centroid > 1.5 m apart → never merge (kills "9 × 5 m bbox spanning the room" failure).
   - **Class gate** — reject different class groups beyond `cross_class_centroid_max_m`; configured confusable classes share one group.
   - **Threshold** — agg_sim < 0.85 (`merge_threshold`) → spawn new object instead.
5. **Project to registry.** A persistent `MapObjectList.uuid → ObjectRegistry.object_id` cache keeps registry IDs stable across ticks. Bounding boxes are yaw-only (numpy 2D PCA on the XY footprint, no Open3D OBB — `get_oriented_bounding_box(robust=True)` segfaults qhull on near-coplanar pcds), with 5–95 percentile extents to ignore depth-spike outliers.

Native environments link to the resolved host Python executable so pruning old environments preserves later builds and backend switches.

ConceptGraphs uses Torch FP32 by default. Fixed YOLO class features are cached; the temporary text encoder is released before camera inference. The previous CLIP fp16 override is removed; Torch does not read SCENE_CLIP_FP32 or SCENE_CG_CLIP_FP32. Set `SCENE_CG_INFERENCE=tensorrt` before building and starting to use FP32 TensorRT for YOLO, SAM and CLIP visual, with CPU ONNX Runtime for text. Both implementations share point-cloud fusion and object retention. Lite and Full use the same TensorRT export, build and runtime path. The selected SAM and CLIP models supply preprocessing, feature dimensions and tokenizer context length through export metadata. Selecting TensorRT also selects ConceptGraphs when no mapper is configured. DualMap Lite selects MobileSAM and MobileCLIP-S2 through the same model preparation and inference implementation. FP32 engine builds disable TF32 and verify numerical outputs before publication.

Full selects SAM-L and CLIP ViT-H-14. Build and start with `SCENE_PROFILE=full`. The build downloads missing Full weights into `docker/_weights/full`, or into `SCENE_MODELS_DIR` when set, using the same mirror fallback, cache and resumable downloads as Lite. Existing checkpoints are reused. Explicit weight paths must name existing local files; they are never replaced with a different checkpoint. Containers use `/opt/models/full`. The Jetson Dockerfile build stages the selected weights and exports them inside the image. Full needs more memory than Lite; support in the code does not establish that it fits every Jetson.

Exports include `model-config.json` and ONNX external weight files (`.onnx.data`). Copy them together with the graphs and numerical references. Preparation and engine caches distinguish model selections and external weights. Startup rejects exports for a different profile or CLIP model; rebuild before switching. Legacy exports without metadata remain usable only as Lite/ViT-B-32. The shared pipeline has real-weight export and ONNX Runtime parity checks for SAM-L and ViT-H-14. On Orin Nano Super 8 GB / L4T 39.2.1, Full preparation failed GPU allocations while compiling the SAM-L encoder and CLIP visual tower, including isolated build attempts. Full TensorRT has not passed deployment acceptance on that board. Lite remains the accepted TensorRT model set there. Full passed native preparation, real-image inference and service lifecycle tests on Orin NX 16 GB / L4T 36.4.3 / CUDA 12.6 / TensorRT 10.7. Live-camera mapping was not tested.

## Switching inference implementations

From `system/scene`, use the same environment for build and boot:

```bash
export SCENE_CG_INFERENCE=tensorrt  # default: torch
RBNX_BUILD_TARGET=jetson-native bash scripts/build.sh
ROBONIX_SCENE_FORCE=native bash scripts/start.sh
```

The build downloads source weights using the normal model cache, installs export/runtime dependencies, exports ONNX locally using the installed Torch, and builds and numerically verifies engines on the GPU. No second machine is needed. Export runs in separate processes per model to release preparation memory. Torch remains installed; the TensorRT service process does not import it. Native deployment still requires the host JetPack Torch/CUDA stack below.

The first TensorRT build can take several minutes and requires extra disk and memory for conversion. Later builds reuse exports fingerprinted by source weights, exporter and package versions. Engines are fingerprinted by ONNX, TensorRT version, GPU architecture and build settings. A failed preparation leaves the previously published export selection intact and does not stop a running service. Startup only checks caches; it never exports or compiles and never falls back silently to Torch. Rebuild after changing the selection or models. Live switching inside an already running service is not supported.

To return to Torch, set `SCENE_CG_INFERENCE=torch` and build/boot normally. TensorRT caches are retained. `SCENE_ONNX_DIR` and `SCENE_ENGINE_CACHE_DIR` can override the native export and engine locations; their defaults are `docker/_weights/onnx` and `~/.cache/robonix/scene-engines`. The export cache keeps the current and previous published model sets.

For Docker targets, use the same option with the existing manifests. The image adds conversion and TensorRT dependencies only when selected. After image construction, a temporary GPU container prepares models in a host cache: `rbnx-build/docker-models` for packaged Jetson images, or `rbnx-build/tensorrt` for x86 images. The service mounts the selected cache read-only. This requires the NVIDIA container runtime on the target. Torch remains the default for both x86 and Jetson Docker images.

Advanced/offline setups may still stage ONNX/NPZ files directly and use `scripts/build_engines.py --models-dir DIR --verify`. The cost page's `gpu_engine_mb` reports TensorRT execution-context memory, excluding weights, I/O buffers and driver overhead; Torch reports its allocator statistics.

## Deployment targets (x86 / Jetson)

Unlike the Rust system binaries (atlas / executor / pilot / liaison — one static binary, architecture-agnostic), scene ships a heavy Python + CUDA perception stack, so it is **platform-specific at both build and run time**. One repo covers three targets, picked by the per-target package manifest (`rbnx deploy` selects it via the deploy entry's `manifest:` field):

| Target                   | manifest                              | torch source                                              | how it runs                             |
| ------------------------ | ------------------------------------- | --------------------------------------------------------- | --------------------------------------- |
| **x86-docker** (default) | `package_manifest.yaml`               | cu128 x86 wheels baked into `docker/Dockerfile`           | `docker run --gpus all`                 |
| **jetson-docker**        | `package_manifest.jetson-docker.yaml` | NVIDIA jetson-ai-lab wheels in `docker/Dockerfile.jetson` | `docker run --runtime nvidia`           |
| **jetson-native**        | `package_manifest.jetson-native.yaml` | validated host Torch or pinned ARM wheels (no image)      | host `python3 -m scene_service.service` |

`scripts/build.sh` branches on `RBNX_BUILD_TARGET`; `scripts/start.sh` branches on `ROBONIX_SCENE_FORCE` (`native`/`docker`, or auto from `ROBONIX_SCENE_PLATFORM=jetson_orin`). Use jetson-docker for repeatable deployment with application code, ROS and GPU libraries in one image. Native deployment reuses the host environment and remains useful for development or systems without Docker GPU support.

### Automatic Jetson Docker preparation

The Docker target selects a pinned base image, ROS distribution and ARM Torch wheels from `scripts/docker_profiles.json`. Supported profiles cover Orin on L4T 36.4.x / Ubuntu 22.04 and L4T 39.2.x / Ubuntu 24.04. The host needs Docker, NVIDIA Container Toolkit and the Robonix build tools. Host Torch and ROS are not required. Unrecognized platform combinations stop before image construction.

Orin Nano and Orin NX use the same build target. SDK selection follows the host L4T and Ubuntu versions. Initialize the capability library submodules from the repository root before building:

```bash
git submodule update --init --recursive capabilities/lib
```

```bash
python3 scripts/prepare_docker.py --plan
RBNX_BUILD_TARGET=jetson-docker bash scripts/build.sh
ROBONIX_SCENE_FORCE=docker bash scripts/start.sh

# Switch the same deployment to TensorRT.
SCENE_CG_INFERENCE=tensorrt RBNX_BUILD_TARGET=jetson-docker bash scripts/build.sh
SCENE_CG_INFERENCE=tensorrt ROBONIX_SCENE_FORCE=docker bash scripts/start.sh
```

The build validates CUDA convolution, torchvision NMS and Scene perception in an isolated candidate container before selecting the local image for startup. TensorRT builds also export models and verify engines on the target GPU. Model caches are separated by GPU hardware and the image's frozen SDK dependencies. Code-only rebuilds can reuse compatible engines.

The launcher uses the verified image ID and baked application code, API, protobuf stubs and ROS map messages. It mounts persistent Scene data and a read-only model cache. Source changes, backend changes and unsupported TensorRT launch options are rejected before replacing the service container. A failed build preserves the previous verified image and model cache. Model-cache cleanup retains the current and previous generations; superseded images use normal Docker cleanup.

Jetson packaged images support ConceptGraphs and DualMap. Set `SCENE_PERCEPTION_BACKEND=dualmap` for DualMap. The build stages the selected Lite or Full weights into the image. For ConceptGraphs, `SCENE_MODELS_DIR` can select a local Full model directory; missing default files are downloaded there. Build proxy arguments remain opt-in through `RBNX_BUILD_PROXY=1`.

### Prebuilt x86 Docker images

The [Scene images workflow](../../.github/workflows/scene-images.yml) publishes Humble Lite Torch images for x86-64 to GHCR on relevant pushes to `main`, `dev` or `adopt/upstream-dev`. Changes to the workflow itself also trigger a build. The manual run button requires the workflow on the default branch. Use the repository printed in the workflow summary. Authenticate with `docker login ghcr.io` first if the package is private.

```bash
export ROBONIX_SCENE_PREBUILT=ghcr.io/owner/repository/scene
rbnx build -p system/scene
```

Use only a trusted repository. The build checks the local image tags derived from the Dockerfiles, dependencies and model preparation scripts, then pulls missing tags. It selects the base image and, unless ConceptGraphs alone is selected, the matching DualMap image. Host code generation and the ROS map interface build still run. If a tag is unavailable the script warns and builds locally. Leave the variable unset for local builds. Custom checkpoint paths, other platforms, Full, TensorRT and `--clean` also use the local build.

### Local Dockerfile deployment

The build may pull the upstream NVIDIA/ROS base image and download package dependencies.

```bash
# Torch is the default; set this only for TensorRT.
export SCENE_CG_INFERENCE=tensorrt
RBNX_BUILD_TARGET=jetson-docker bash scripts/build.sh
ROBONIX_SCENE_FORCE=docker bash scripts/start.sh
```

The TensorRT Dockerfile exports ONNX models and numerical references while building the local image. After construction, the target GPU compiles and validates engines under `rbnx-build/docker-models`. Later starts check and reuse the cache without compiling. Models, SDK and hardware fingerprints separate incompatible caches. Source changes require a local rebuild before startup.

### Automatic Jetson native preparation

Native preparation checks the actual host environment without a board-profile allowlist. It reuses working Torch/torchvision after convolution and NMS tests. When needed, it tries binary packages from the official PyTorch index in an isolated candidate environment. CUDA candidates come from the published indexes, filtered by the driver-reported CUDA API version; GPU tests decide whether the wheel actually supports this device. At most two CUDA indexes are tried, each in a fresh candidate environment. Failures report the installation or GPU-test error and leave the published environment unchanged.

```bash
# Inspect the host without installing anything.
python3 scripts/prepare_native.py --plan
RBNX_BUILD_TARGET=jetson-native bash scripts/build.sh
ROBONIX_SCENE_FORCE=native bash scripts/start.sh
```

Native preparation does not install another CUDA/cuDNN stack, change GPU drivers or add NVIDIA repositories. Pip may install private GPU runtime dependencies inside the candidate venv. Existing ROS installations are preferred. Missing ROS components and TensorRT Python bindings are attempted through the configured OS repositories; configure those repositories first if packages are unavailable. Unknown OS versions need an existing ROS installation or an explicit ROS_DISTRO. System package installation requires root or existing noninteractive sudo.

Scene dependencies live under `rbnx-build/native`, with access to host packages. GPU version constraints protect the selected stack during application installs. TensorRT preparation selects CUDA Python bindings for a working host CUDA runtime and verifies GPU allocation and release before publishing the environment. After preparation and GPU, ROS and database checks pass, one atomic pointer publishes the environment. Startup checks recorded versions without importing Torch. Current and previous generations are retained, including a `requirements.lock` package-version record. `SCENE_NATIVE_PYTHON` selects the base interpreter. A new device passing these checks is not automatically a fully tested hardware support claim.

Fixed SDK combinations belong to Docker profiles. `scripts/native_profiles.json` is retained as a deprecated alias for `docker_profiles.json`; Native does not use it to select packages or reject hosts.

With `ROBONIX_LLM_CATALOG` configured, native startup uses the [catalog launcher](../../pylib/robonix-api/robonix_api/llm/README.md#deployment) to pass only declared model keys and supported runtime settings to Scene.

Native Scene inherits the host ROS 2 transport configuration. Set `RMW_IMPLEMENTATION` explicitly when the rest of the deployment uses a non-default transport.

## Perception profiles and backends

Two manifest keys under `system.scene.config.perception` decide how much compute Scene spends and which mapper does the work:

| key       | values                                | meaning                                                                                                                                                                                                                                                                                                                         |
| --------- | ------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `profile` | `lite` (default), `full`, `annotate`  | model set / compute budget. `lite` is the small set (~4 GB of video memory), `full` the paper-tier set (SAM-L + CLIP ViT-H-14, downloaded during build; `SCENE_MODELS_DIR` overrides the directory), `annotate` turns object recognition off and keeps only manual regions and geometric queries. Env fallback `SCENE_PROFILE`. |
| `backend` | `concept_graphs` (default), `dualmap` | which open-vocabulary mapper runs on the RGB-D stream. Env fallback `SCENE_PERCEPTION_BACKEND`.                                                                                                                                                                                                                                 |

Both backends take the same inputs (RGB, depth, intrinsics, camera→map transform) and feed the same `ObjectRegistry`, so `list_objects` / `goal_near` / relations / the web UI / persistence / the Replica export do not change.

`dualmap` runs DualMap's detector and local map ([Eku127/DualMap](https://github.com/Eku127/DualMap), RA-L 2025, Apache-2.0: YOLO-World + FastSAM/MobileSAM + MobileCLIP-S2 with a Bayesian class filter) at 0.4-0.7 s per frame in 2.3 GB of video memory. It needs the image built from `docker/Dockerfile.dualmap` (DualMap source at a pinned commit plus its two extra weights) and is selected per deployment:

Native and Jetson Docker builds also prepare DualMap when `SCENE_PERCEPTION_BACKEND=dualmap` is set. The build verifies the pinned source archive and applies `docker/dualmap-inference.patch`. The patch injects Scene's shared inference implementation and uses NumPy for association and point-cloud projection; DualMap keeps its local/global map and object lifecycle rules. These detection rules apply to both Torch and TensorRT. When YOLO filtering leaves no detections, surviving FastSAM masks remain available as unknown observations; `keep_unknown` enables their admission through the map filters. Duplicate-mask filtering ranks near-equal areas by detection confidence, then class ID. The tolerance is one pixel or 0.1% of the larger mask, whichever is greater; larger area differences retain DualMap's configured size preference. Native builds install the same pinned Rerun SDK and browser assets as Docker. Assets are cached by SDK version inside the prepared Python environment; startup selects that directory and its `rerun` executable automatically.

Point-cloud subsampling uses frame-indexed pixel ranks so a small mask-boundary change does not reshuffle the whole sample. RGB remains the map/CLIP format; detector and segmenter calls convert to their BGR input format. Visual association multiplies row-normalized feature matrices directly, keeping temporary storage proportional to the inputs and the pairwise score matrix.

Local CLIP checkpoints reuse published preprocessing when the model's pretrained variants agree. This preserves MobileCLIP-S2's zero mean, unit standard deviation and bilinear resize. Torch image encoding disables cuDNN TF32 within the call and restores the previous setting. ONNX export expands supported fused visual attention after checking it against the original model; TensorRT preparation checks each reference embedding, including black and white image inputs.

Torch retains Ultralytics' default 640 rectangular preprocessing. TensorRT uses 672 square inputs, so switching backends can change detections. Numerical backend comparisons must use the same input preprocessing.

Set both `SCENE_PERCEPTION_BACKEND=dualmap` and `SCENE_CG_INFERENCE=tensorrt` before building and starting. Torch and TensorRT support Lite and Full, FastSAM, unknown segments, local/global mapping and the optional `SCENE_EXPORT_CG_PICKLE` Replica export. DualMap uses MobileSAM and MobileCLIP-S2 for both recognition profiles. Annotate reuses the Lite build artifacts and runs without perception. Torch remains the default.

DualMap builds prepare FastSAM and a separate ViT-B-32 text graph for Replica's feature space. FastSAM is loaded when `use_fastsam` is enabled (by default this follows `keep_unknown`); the Replica encoder is loaded when exporting. FastSAM retains 1024-pixel, stride-aligned rectangular preprocessing through a dynamic-shape TensorRT engine. Unknown segments are also retained when YOLO finds no named objects. Mask overlap filtering uses NumPy with one mask-sized boolean workspace.

`SCENE_DUALMAP_EXPORT_CLIP` can select an existing local ViT-B-32 checkpoint for Replica export. Rebuild after changing it. Export errors propagate to the caller; a failed encoder cannot produce zero feature vectors.

With the DualMap and pytest dependencies installed, run the prepared-source filter regressions from `system/scene`:

```sh
SCENE_DUALMAP_ROOT="$(python3 scripts/prepare_dualmap.py)" python3 -m pytest tests/test_dualmap_filter.py
```

```yaml
system:
  scene:
    config:
      perception:
        backend: dualmap
        # DualMap's local ("concrete") map associates observations by geometry
        # + CLIP and keeps every stable track; that is the mode its own Replica
        # evaluation runs in and the default here. Its global ("abstract") map
        # is a navigation memory: it keeps only low-mobility anchors, merged
        # across classes by top-down 2D overlap, and drops every other stable
        # track once it leaves view. Turn it on with global_map: true when the
        # deployment wants that memory rather than an inventory.
        dualmap:
          # YOLO-World vocabulary for this deployment; omit for DualMap's general indoor list.
          classes: [chair, table, sofa, bed, door, window, lamp, tv, shelf, plant]
          keep_unknown: false     # keep FastSAM segments YOLO-World could not name
          use_fastsam: false      # defaults to keep_unknown: FastSAM only adds unnamed segments
          # keyframe gate (DualMap's rule): a frame is mapped only after the camera
          # moved this far / turned this much, or this long passed. Feeding every
          # frame fragments objects; on a robot a frame without motion adds nothing.
          keyframe_translation_m: 0.1
          keyframe_rotation_deg: 3.0
          keyframe_time_s: 5.0
          merge_every_keyframes: 20   # DualMap's local-map self-merge cadence (0 = off)
          min_observations: 1         # tracks seen in fewer keyframes stay out of the registry
          stable_only: false          # additionally require DualMap's own stable flag
          # Optional floor gate: drop tracks whose points all lie within 5 cm
          # of the floor. Off by default — it also drops rugs and carpets.
          floor_gate: false
          floor_z_m: 0.0
          # DualMap's object lifecycle, passed through to its own config. A
          # track needs stable_num observations to become stable (default 8,
          # sized for a dataset replay that maps every frame); one that leaves
          # the active_window_size most recent frames without getting there is
          # deleted after max_pending_count rounds, and one that IS stable is
          # promoted to the global map after the same count. A robot mapping
          # keyframes at walking pace sees each object a handful of times, so
          # stable_num has to match the observation rate or the map empties out
          # behind the robot. Leave the other two alone: raising
          # max_pending_count also delays promotion, and the global map is
          # where objects reported under several labels get merged.
          stable_num: 3
          # Association: an observation joins a track when cos(CLIP) + point
          # overlap > sim_threshold (1.2), and overlap counts points within
          # downsample_voxel_size (0.02) of the track. The voxel must exceed
          # the SLAM pose error between keyframes or nothing ever associates.
          downsample_voxel_size: 0.05
          # DualMap's own duplicate merge (every merge_every_keyframes) joins
          # tracks whose point overlap exceeds merge_sim_threshold (0.9 by
          # default — never fires under a robot's pose error).
          merge_sim_threshold: 0.3
```

```bash
ROBONIX_SCENE_IMAGE=robonix-scene-dualmap SCENE_PERCEPTION_BACKEND=dualmap bash scripts/start.sh
```

**The image must carry DualMap's source.** `docker/Dockerfile.dualmap` clones it to `/opt/dualmap`; an image built without that step starts and then fails activation with `DualMap root /opt/dualmap has no config/ directory`. Check before booting:

```bash
docker run --rm --entrypoint bash <image> -lc 'ls /opt/dualmap/config >/dev/null && python3 -c "import rerun"'
```

### Both backends take knobs, and the default one takes more

`perception.concept_graphs` and `perception.dualmap` are each a mapping passed to the backend that reads them. An unknown key in either fails the boot naming it, so what they accept is a closed set: 39 keys for `concept_graphs`, 19 for `dualmap`. `config.spec` documents every one of them, grouped by what it does; this section covers the group most deployments actually reach for.

**When one object comes back as several.** A run of office shelving reported as `cabinet_0006`, `shelf_0009`, `cabinet_0012` is the association gates being tighter than the pose error between the views that saw it. The merge criterion is point-cloud overlap, and two adjacent segments of one long object do not overlap each other, so the distance gate never gets a say. For `concept_graphs`:

| key                          | default | what to try                                                               |
| ---------------------------- | ------- | ------------------------------------------------------------------------- |
| `merge_threshold`            | 0.85    | the per-tick overlap gate. 0.85 asks for near-identical clouds            |
| `same_class_merge_dist_m`    | 0.4     | two of one class closer than this are one object                          |
| `cross_class_centroid_max_m` | 0.5     | likewise across classes -- the cabinet/shelf case                         |
| `merge_overlap_thresh`       | 0.5     | the periodic pass's gate, which is where cross-view merging happens       |
| `max_merge_dist_m`           | 1.5     | a hard centroid gate; it only bounds the above, it does not cause merging |

These are also `SCENE_CG_*` environment variables, which is the point: the detector exposes them so the split can be tuned on a running robot without a rebuild.

For `dualmap` the equivalent is `merge_sim_threshold` (0.9 upstream, which never fires under a robot's pose error) with `merge_every_keyframes`, and `global_map: true`, whose abstract map merges across classes by top-down 2D overlap.

### Every `perception.dualmap` key

Unknown keys fail at load rather than being ignored, so this list is the whole surface. The four in bold are the ones a deployment usually has to set; the defaults of the rest come from DualMap's own configuration and are sized for a dataset replay.

| key                          | default                          | what it does                                                                                                                                                                                                                                                                                                           |
| ---------------------------- | -------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **`classes`**                | DualMap's 101-name domestic list | YOLO-World vocabulary. A detector can only answer with a name it was given: on the office world the domestic list cost 0.41 label accuracy against 0.82 with a 40-name office list.                                                                                                                                    |
| **`stable_num`**             | 8                                | observations before a track counts as stable. Sized for a replay that maps every frame; a robot at walking pace sees each object a handful of times, and at 8 one 180 s office run went from 65 tracks to 1.                                                                                                           |
| `active_window_size`         | 10                               | how many processed keyframes count as active; skipped frames do not age tracks. A track that leaves this window without becoming stable is dropped.                                                                                                                                                                    |
| `max_pending_count`          | 5                                | rounds an unstable track survives outside that window. Raising it also delays promotion to the global map.                                                                                                                                                                                                             |
| **`keyframe_translation_m`** | 0.1                              | map a frame only after this much travel                                                                                                                                                                                                                                                                                |
| **`keyframe_rotation_deg`**  | 3.0                              | …or this much turn                                                                                                                                                                                                                                                                                                     |
| `keyframe_time_s`            | 5.0                              | …or this long since the last mapped frame                                                                                                                                                                                                                                                                              |
| `sim_threshold`              | 1.2                              | an observation joins a track when cos(CLIP) + point overlap exceeds this                                                                                                                                                                                                                                               |
| `downsample_voxel_size`      | 0.02                             | the radius "overlap" counts within. Must exceed the SLAM pose error between keyframes or nothing ever associates and every keyframe starts a new track.                                                                                                                                                                |
| `merge_every_keyframes`      | 20                               | self-merge cadence for the local map; 0 disables                                                                                                                                                                                                                                                                       |
| `merge_sim_threshold`        | 0.9                              | point overlap two tracks need to be merged. Upstream's 0.9 never fires under a robot's pose error; 0.3 does.                                                                                                                                                                                                           |
| `global_map`                 | `false`                          | run DualMap's abstract map as well. It merges across classes by top-down 2D overlap — the mechanism aimed at one workstation reported as tv + speaker + desk — but keeps only low-mobility anchors and drops every other stable track once it leaves view. An inventory wants it off; a navigation memory wants it on. |
| `min_observations`           | 1                                | keyframes a track must be seen in to enter the registry                                                                                                                                                                                                                                                                |
| `stable_only`                | `false`                          | additionally require DualMap's own stable flag                                                                                                                                                                                                                                                                         |
| `keep_unknown`               | `false`                          | keep FastSAM segments YOLO-World could not name                                                                                                                                                                                                                                                                        |
| `use_fastsam`                | follows `keep_unknown`           | FastSAM only adds unnamed segments                                                                                                                                                                                                                                                                                     |
| `floor_gate`                 | `false`                          | drop tracks whose points all lie within 5 cm of the floor. Off because it also drops rugs and carpets.                                                                                                                                                                                                                 |
| `floor_z_m`                  | 0.0                              | where that floor is                                                                                                                                                                                                                                                                                                    |
| `device`                     | `cuda`                           | torch device for DualMap's models                                                                                                                                                                                                                                                                                      |

### How these numbers were produced

The scorer and the ground-truth extraction are in this repository:

|                                         |                                                                                                                                          |
| --------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| `testing/export_webots_scene_truth.py`  | reads a Webots `.wbt`, resolves the named fixtures, and writes the truth file                                                            |
| `testing/scene_quality_ground_truth.py` | the extraction and the metrics behind it                                                                                                 |
| `testing/evaluate_webots_scene.py`      | scores a live Scene (or a saved `/api/state`) against that truth                                                                         |
| `testing/judge_scene_labels.py`         | asks a model whether two category names mean the same kind of object, so `tv` against `television` is not counted as a recognition error |

**The runner that drove them is not.** Scoring a round needs one more piece: a sweep that drives the tour, records which truth objects were physically visible, and resolves the transform between the simulator's world frame and the map Scene built. `evaluate_webots_scene.py` takes that last part -- `truth_alignment` -- from the sweep's output file. Without it the truth stays in world coordinates while Scene's objects are in map coordinates, nothing matches, and the score is not a measurement of anything.

That sweep, the motion and visibility helpers, and the report renderer were taken out to keep this change to the backend and what scores it. So the tables below are not reproducible from this branch alone. They were measured with the harness on `scene-benchmark-harness`, which is where it lives.

### Measured

Office world, only `perception.backend` changed, medians over n rounds against the 51 ground-truth objects the robot saw:

| backend                 | n   | P     | R     | F1    | label acc | TP  | dup | ghost |
| ----------------------- | --- | ----- | ----- | ----- | --------- | --- | --- | ----- |
| `concept_graphs`        | 2   | 0.813 | 0.480 | 0.603 | 0.714     | 24  | 3   | 2     |
| `dualmap` + office list | 3   | 0.620 | 0.608 | 0.614 | 0.700     | 31  | 5   | 11    |

The two are level on F1 — the two `concept_graphs` rounds differ from each other by 0.079, which is the size of the gap. They trade: `concept_graphs` is the more precise and finds fewer objects, `dualmap` finds more and pays in ghosts.

What separates them is cost. CPU 24% against 94% of a core, because DualMap runs detection, segmentation and encoding only after 0.15 m of travel or 5 degrees of turn rather than every tick. Steady container memory 2.3 GB against 2.8 GB. And on one tour the in-repo backend's resident set stepped from 2.8 GB to 22.0 GB within a single sampling interval, held two and a half minutes, and fell to 0.9 GB as the container restarted; DualMap stayed flat on the same route. That is a property of the pipeline rather than of this deployment — ConceptGraphs retains each object's full point cloud because its association measure is a nearest-neighbour ratio between clouds, and DualMap's own paper reports a 23.5 GB peak for it on Replica against 4.6 GB for itself.

Wrapping either pipeline in Scene costs nothing measurable: over four Replica scenes the difference between upstream and wrapped is −0.91 mIoU for ConceptGraphs and +1.43 for DualMap, with the per-scene signs disagreeing in both cases.

The vocabulary is a larger lever than the backend. Give each deployment the object names it cares about.

## Relations (`scene_graph/`)

Relations are produced **VLM-primary**: an image-grounded VLM owns the relational + semantic edges, geometry keeps only the metric robot-actionable ones. Two layers write disjoint slices of one store (`scene_graph/store.py`), composed on read by `get_snapshot()` — the shape the MCP tools (`get_scene_graph` / `list_relations` / `get_object_context`) and `/api/state` consume:

- **Fast geometric loop** (`geometric_loop.py`, ~3 Hz, always on — even without VLM creds). Emits only **`reachable_by`** (a real 3D gripper→object distance the robot acts on). `near` is not an edge (proximity is served by `get_object_context.nearby_objects`). Contact/containment is **no longer** computed here: the old AABB tests misfired on full-volume boxes (couldn't fire "monitor on desk") and same-surface objects (invented "monitor on_top_of keyboard"). A debounce hysteresis band absorbs EMA pose jitter.
- **Image-grounded VLM** (`builder.py` + `image_relations.py`, ~30 s, gated by `SCENE_GRAPH_ENABLED`). Each rebuild projects the tracked objects into the current RGB keyframe (via the perception detector's `latest_frame_bundle()` — `K` + camera→map transform), draws numbered boxes, and asks the VLM in **one multimodal call** to enumerate the relations among the numbered objects (`on_top_of` / `under` / `inside` / `contains` / `attached_to` / `part_of` / `same_object`); box numbers map back to `object_id`. Reuses the env `VLM_MODEL`/`VLM_REASONING_EFFORT`. Edge hysteresis carries prior edges across a transient empty/failed round.

Why image-grounded: contact/containment is exactly where coordinate-only reasoning fails (perspective, full-volume bboxes), and a VLM reads it holistically from the image. When no camera frame bundle is available (e.g. the visual-tier VLM detector, which has no camera→map transform), the builder **falls back** to the legacy text-only per-pair inference (`SCENE_GRAPH_IMAGE_RELATIONS=false` forces this path). **Object identity must be stable for any of this to be useful** — see the merge/identity knobs below.

## Build + run

### Canonical Webots demo (sim + full stack)

```bash
git clone --recursive https://github.com/syswonder/robonix
cd robonix/rust && make install      # rbnx + atlas + pilot + executor + codegen → ~/.cargo/bin

# Build the scene image once. Pulls torch+cu124 wheels and the
# concept-graphs source; pre-fetches YOLO-World + MobileSAM .pt to
# docker/_weights/ so the docker layer stays cache-friendly. This includes the
# OpenCLIP checkpoint, avoiding Hugging Face metadata calls inside BuildKit.
#
# Pick the ROS distro BEFORE this first build (default humble) — see
# "ROS distro" below. e.g.  ROBONIX_SCENE_ROS_DISTRO=jazzy bash scripts/build.sh
cd ../system/scene && bash scripts/build.sh

# T1 — sim. Bring up Webots + chassis driver + camera + lidar in
# their own docker compose stack. The script also auto-launches rviz2
# inside the sim container; if you don't want rviz, edit sim/start.sh.
cd ../../examples/webots && bash sim/start.sh

# T2 — robonix stack. atlas + executor + pilot + 3 primitives +
# scene + mapping (rtabmap) + simple_nav + explore. 11 components up.
export DISPLAY=:0                    # sim's webots/rviz need an X display
rbnx boot
```

When `rbnx boot` finishes (11 components running):

- **Web UI** — http://localhost:50107 (2D occupancy + objects on the left, 3D point clouds + bboxes on the right)
- **rviz2** — already up inside the sim container (map, scan, /tf, /goal_pose). Use the "2D Nav Goal" tool to drive the robot manually via simple_nav.
- **MCP tools** — `rbnx tools | grep scene`

### Drive the robot to populate the map

Use natural language so Pilot runs the explore skill:

```bash
# 3rd terminal, anywhere on the host
rbnx ask "thoroughly explore the entire room, and wait for explore to finish"
```

Pilot calls `skill/explore/explore`, polls `status` every few seconds, and lets rtabmap + scene fill in the map as the robot frontiers across the room. With the default Webots Tiago scene this takes ~3–4 minutes to cover ~6 frontier hops.

For interactive use: `rbnx chat`, type `explore the environment`; Esc cancels current reasoning, `Ctrl+C` exits.

Within ~15 s of the explore goal landing you should see: the robot moving in rviz / Webots; 2D occupancy updating (web UI left panel); objects accumulating in the 3D panel and the scene registry (`list_objects` / `get_scene_graph` via `rbnx tools`); live RGB + depth in the cam panel (third column).

### Just scene, attached to your own webots/sim

```bash
cd system/scene
bash scripts/build.sh                # one-time
bash scripts/start.sh                # docker run, stays foreground
```

Scene auto-discovers data providers from Atlas. At startup it walks the fixed contract list in `scene_service/service.py` (`_SCENE_CONTRACTS`), asks Atlas for providers that implement those contracts, connects to their ROS 2 `topic_out` interfaces, and subscribes only to what the deployment actually exposes.

For a robot with more than one camera, pin Scene to one RGB-D provider in the deployment manifest:

```yaml
system:
  scene:
    manifest: package_manifest.jetson-native.yaml
    config:
      camera_provider_id: front_rgbd_camera
      web_port: 50107
      # rerun (default) | off. rerun draws the map pages; the scene
      # docker image ships it.
      web_viewer: rerun
```

The value is the camera package entry's `name` (and therefore its Atlas provider id). Scene resolves `rgb`, `depth`, `intrinsics`, and `extrinsics` from that same provider so streams and calibration from different cameras are never mixed. The selected provider must expose both `camera/rgb` and `camera/depth` for RGB-D perception. Omitting `camera_provider_id` preserves the legacy auto-discovery behaviour for single-camera deployments.

Scene supports lifecycle initialization, activation, and clean shutdown. `CMD_DEACTIVATE` is not yet a pause operation: Scene rejects it as deferred and remains `ACTIVE`, because its ROS subscriptions, perception workers, and Web UI cannot currently be paused atomically. Use `CMD_SHUTDOWN` to stop Scene. A successful shutdown reply is sent only after perception, ROS, graph/background tasks, the Web UI serving task/socket, and the object store have all closed, so an immediate restart can rebind the same web port.

The default RMW is Zenoh (`RMW_IMPLEMENTATION=rmw_zenoh_cpp`). For single-host deployments the default local router/session is used; advanced deployments can override it with `ROBONIX_ZENOH_ROUTER`, `ROBONIX_ZENOH_MODE`, and `ROBONIX_ZENOH_LISTEN`. Fast DDS can still be tested by setting `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, but it is not the default path.

Useful input contracts include:

- `robonix/primitive/camera/rgb` (`sensor_msgs/Image`)
- `robonix/primitive/camera/depth` (`sensor_msgs/Image`, 32FC1 metres or 16UC1 mm)
- `robonix/primitive/camera/intrinsics` (`sensor_msgs/CameraInfo`)
- `robonix/primitive/camera/extrinsics` (`geometry_msgs/TransformStamped`)
- `robonix/service/map/pose` (`geometry_msgs/PoseWithCovarianceStamped`)
- `robonix/service/map/odom` (`nav_msgs/Odometry`, compatibility fallback)
- `robonix/service/map/occupancy_grid` (`nav_msgs/OccupancyGrid`)

Scene's robot marker and self context come primarily from `robonix/service/map/pose`, not from the camera and not from raw chassis odom. The mapping/localization provider must publish a globally corrected `PoseWithCovarianceStamped` for the configured robot body (`base_link` by default); Scene adopts its `header.frame_id` as the world frame. `service/map/odom` and TF2 are not equivalent pose sources: TF is authoritative, corrected pose is the first contract fallback, and raw odometry is the final contract fallback. Metric RGB-D projection resolves the selected camera frame directly through TF first. Only when that lookup is unavailable does Scene compose the pose with `primitive/camera/extrinsics`. In that fallback message, `header.frame_id` must be the expected robot body frame (`base_link` by default), `child_frame_id` must equal the selected camera optical frame, and `transform` is `T(parent ← child)`: it converts points from the camera optical frame into the parent frame. Scene rejects missing or mismatched frame ids instead of composing incompatible frames. Deployments with a complete URDF and TF tree should not publish a second transform with the opposite direction.

While a named map with a confirmed lifecycle generation is active, a temporary loss of corrected pose samples withholds odometry in a different frame. Scene keeps its selected world frame and waits for a fresh corrected pose. Odometry in that same frame and odometry-only startup remain supported.

When localization replaces an odometry frame, DualMap discards its old-frame tracks, clears its local/global maps and keyframe cache, and withholds those registry objects until they are seen again in the new frame. It does not relabel old coordinates or bypass the goal frame check. Both metric backends reject a queued registry snapshot if localization has changed its frame.

For robots whose body frame is not `base_link`, set `base_frame` under `system.scene.config` (or `SCENE_BASE_FRAME`). This is an assertion about the body represented by the fallback pose and the required parent of camera extrinsics. If odometry is selected, its non-empty `child_frame_id` must match the assertion or that sample is rejected. When `base_frame` is omitted, a preferred `PoseWithCovarianceStamped` represents `base_link`; an odometry-only fallback uses that selected message's own `child_frame_id` (then `base_link` if the field is empty). An unselected odometry sample never changes the frame used for a preferred pose sample.

If your camera frame is not the deployment default, override it when starting scene:

```bash
SCENE_CAMERA_FRAME=my_camera_optical bash scripts/start.sh
```

## ROS distro

Scene is the **only** Robonix component that consumes ROS topics to get its data, and it does **not** hard-pin a ROS 2 release. The distro is a build-time choice; the image base, the `ros-<distro>-*` apt packages, and the runtime `source /opt/ros/<distro>/setup.bash` all follow one variable.

Supported (these have the `tf2` + `zenoh-bridge-dds` packages scene needs): **humble** (default, verified), **iron**, **jazzy**, **rolling**.

Pick it with the **`ROBONIX_SCENE_ROS_DISTRO` environment variable**, set **before the first `rbnx build` / `scripts/build.sh`** — switching distro means rebuilding the image. `rbnx build` inherits your shell environment, so the variable reaches `build.sh` either way:

```bash
# via rbnx (the variable propagates through to scene's build.sh):
ROBONIX_SCENE_ROS_DISTRO=jazzy rbnx build -p system/scene

# or building the package directly:
ROBONIX_SCENE_ROS_DISTRO=jazzy bash system/scene/scripts/build.sh
```

The chosen distro is echoed at build time (`[build] ROS distro: …`). At runtime the container sources that distro's `setup.bash`; nothing else in scene references a distro. Default builds (variable unset) are unchanged — plain `humble`.

### Offline-friendly Docker frontend and model cache

Scene uses the Docker/BuildKit daemon's bundled Dockerfile frontend by default, so a cached rebuild does not need to query the `docker/dockerfile` registry tag. Builders that require a pinned or mirrored frontend can opt in:

```bash
ROBONIX_SCENE_BUILDKIT_SYNTAX=registry.example/docker/dockerfile:1.7@sha256:<digest> \
    bash scripts/build.sh
```

Model files are downloaded on the host with retries, staged under the ignored `docker/_weights/` build context (DualMap's FastSAM and MobileCLIP-S2 under `docker/_build/dualmap-models/`), and reused through `ROBONIX_MODEL_CACHE_DIR`. OpenCLIP uses the staged `open_clip_pytorch_model.bin` directly instead of resolving a symbolic model name through the Hugging Face metadata API. `RBNX_HF_MIRROR` selects the Hugging Face mirror endpoint (default `https://hf-mirror.com`); the canonical `https://huggingface.co` file URL is always tried as a fallback. Set `RBNX_HF_MIRROR=` to skip the mirror.

## Configuration knobs (env vars)

| Env                                                                                        | Default                                                                                                             | Notes                                                                                                                                                                                                                                                                                                                                                     |
| ------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `SCENE_OPEN_VOCAB_CLASSES`                                                                 | (55-entry default)                                                                                                  | comma-separated YOLO-World class list                                                                                                                                                                                                                                                                                                                     |
| `SCENE_CG_FORCE_CPU`                                                                       | \`\`                                                                                                                | set to `1` to force CPU mode (~3× slower)                                                                                                                                                                                                                                                                                                                 |
| `SCENE_PERCEPTION_WAIT_S`                                                                  | `30`                                                                                                                | how long to wait for camera providers before falling back                                                                                                                                                                                                                                                                                                 |
| `SCENE_POSE_MAX_AGE_S`                                                                     | `2.0`                                                                                                               | maximum receipt age in seconds for pose/odometry used in camera-to-world projection; stale samples withhold detections                                                                                                                                                                                                                                    |
| `SCENE_CG_INFERENCE`                                                                       | `torch`                                                                                                             | ConceptGraphs inference: `torch` or `tensorrt`; use the same value for build and boot                                                                                                                                                                                                                                                                     |
| `SCENE_YOLO_WORLD_WEIGHTS`                                                                 | `/opt/models/yolov8l-world.pt`                                                                                      | path inside container                                                                                                                                                                                                                                                                                                                                     |
| `SCENE_MOBILE_SAM_WEIGHTS`                                                                 | Lite: `mobile_sam.pt`; Full: `full/sam_l.pt`                                                                        | Relative defaults are under `/opt/models` in containers or `docker/_weights` on Native. Explicit paths override the profile.                                                                                                                                                                                                                              |
| `SCENE_CLIP_MODEL` / `SCENE_CLIP_PRETRAINED`                                               | Lite: `ViT-B-32` / `open_clip_pytorch_model.bin`; Full: `ViT-H-14` / `full/open_clip_vit_h14_laion2b_s32b_b79k.bin` | Lite and Full weights are downloaded during build; `SCENE_MODELS_DIR` overrides the Full checkpoint directory.                                                                                                                                                                                                                                            |
| `SCENE_CG_MERGE_THRESHOLD`                                                                 | `0.85`                                                                                                              | per-tick merge threshold                                                                                                                                                                                                                                                                                                                                  |
| `SCENE_CG_MAX_MERGE_DIST_M`                                                                | `1.5`                                                                                                               | hard distance gate                                                                                                                                                                                                                                                                                                                                        |
| `SCENE_CG_OBJ_MIN_POINTS`                                                                  | `20`                                                                                                                | periodic-cleanup cull gate; raise to drop sparse/thin objects, lower to keep them (thin objects like keyboards backproject to sparse clouds)                                                                                                                                                                                                              |
| `SCENE_CG_CROSS_CLASS_CENTROID_MAX_M`                                                      | `0.5`                                                                                                               | per-tick class-gate bypass radius: a detection within this of an existing object may merge despite a different class label (handles YOLO label flicker on one fixture)                                                                                                                                                                                    |
| `SCENE_CG_CROSS_CLASS_IOU_THRESH` / `SCENE_CG_CROSS_CLASS_OVERLAP_THRESH`                  | `0.30` / `0.50`                                                                                                     | periodic class-agnostic collapse: fold two records when AABB IoU ≥ first **or** one-inside-other overlap ≥ second, regardless of class/visual sim. Lower to be more aggressive on a flickering desk (`chair` vs `table` split)                                                                                                                            |
| `SCENE_CG_MERGE_OVERLAP_THRESH` / `SCENE_CG_MERGE_VISUAL_SIM_THRESH`                       | `0.50` / `0.65`                                                                                                     | periodic `merge_overlap` pass: fold pairs with pcd-overlap ≥ first **and** CLIP cosine ≥ second                                                                                                                                                                                                                                                           |
| `SCENE_CG_SAME_CLASS_MERGE_DIST_M`                                                         | `0.4`                                                                                                               | lenient dedup: fold two SAME-class (or same `SCENE_CG_MERGE_CLASS_GROUPS` bucket) records whose centroids are within this distance, regardless of visual sim (kills "one keyboard → three"). `0` disables                                                                                                                                                 |
| `SCENE_CG_MERGE_CLASS_GROUPS`                                                              | \`\`                                                                                                                | opt-in confusable-class reconciliation, e.g. `chair,table,desk;sofa,couch` — listed classes share one merge bucket so label flicker across the group collapses while distinct, distant objects stay separate. Empty = off (never relabels)                                                                                                                |
| `SCENE_OBJECT_TTL_SEC`                                                                     | `30`                                                                                                                | how long a soft-evicted (`missing`) object is kept so a re-detection can re-bind its id + observation_count before it is hard-pruned; decouples object identity from per-tick uuid churn                                                                                                                                                                  |
| `SCENE_GRAPH_IMAGE_RELATIONS`                                                              | `true`                                                                                                              | VLM-primary relations: one image-grounded VLM call (projected numbered boxes) owns relational + semantic edges. `false` forces the legacy text-only per-pair inference (also the automatic fallback when no camera frame bundle is available)                                                                                                             |
| `SCENE_GRAPH_IMAGE_MAX_DIM`                                                                | `960`                                                                                                               | longest-side pixel cap for the annotated frame sent to the VLM; bounds image token cost                                                                                                                                                                                                                                                                   |
| `SCENE_GRAPH_IMAGE_REFRESH_SEC`                                                            | `600`                                                                                                               | the same visible objects, unmoved and under the same names, reuse the last image-relation answer for this long however the camera moves; a new object, a moved one or a new caption asks again                                                                                                                                                            |
| `SCENE_VLM_FRAME_CHANGE_THRESHOLD` / `SCENE_GRAPH_IMAGE_CHANGE_THRESHOLD`                  | `0.01` / `0.01`                                                                                                     | maximum normalized RGB RMS across 4x4 blocks in a 32x32 sample; ignores JPEG/sensor noise without averaging away small local objects                                                                                                                                                                                                                      |
| `SCENE_VLM_CACHE_MAX_AGE_SEC`                                                              | `120`                                                                                                               | maximum age of a successful detection cache entry when new camera messages continue to arrive; a frozen camera message never spends an expiry inference, and `0` disables reuse across new messages                                                                                                                                                       |
| `SCENE_VLM_FAILURE_BACKOFF_BASE_SEC` / `SCENE_VLM_FAILURE_BACKOFF_MAX_SEC`                 | `max(detect period, 5)` / `60`                                                                                      | bounded exponential retry window for visual-tier detection failures                                                                                                                                                                                                                                                                                       |
| `SCENE_GRAPH_IMAGE_FAILURE_BACKOFF_BASE_SEC` / `SCENE_GRAPH_IMAGE_FAILURE_BACKOFF_MAX_SEC` | `30` / `300`                                                                                                        | bounded exponential retry window for whole-scene image-relation failures                                                                                                                                                                                                                                                                                  |
| `SCENE_WEB_PORT`                                                                           | `50107`                                                                                                             | web UI port                                                                                                                                                                                                                                                                                                                                               |
| `SCENE_WEB_HOST`                                                                           | `127.0.0.1`                                                                                                         | Web UI bind host. The UI has no authentication and can edit map data; set `0.0.0.0` to reach it from another machine. An explicit Scene config file's `web_host` takes precedence when that launch path provides one.                                                                                                                                     |
| `SCENE_WEB_VIEWER`                                                                         | `rerun`                                                                                                             | `rerun` draws the 3D and 2D map pages with rerun (the scene docker image ships `rerun-sdk` and its browser bundle; without them the pages say why); `off` never starts it. Config key: `web_viewer`.                                                                                                                                                      |
| `SCENE_RERUN_GRPC_PORT`                                                                    | `9876`                                                                                                              | Port the 3D page reads log data from. The 2D page reads the next port up (`9877` by default), so forward both.                                                                                                                                                                                                                                            |
| `SCENE_RERUN_PERIOD_S`                                                                     | `1.0`                                                                                                               | How often the map is published. A tick now sends only what changed, so this sets how quickly the robot's own marker follows it rather than how much data the viewer holds. Raise it when watching over a forwarded connection.                                                                                                                            |
| `SCENE_RERUN_HISTORY`                                                                      | `latest`                                                                                                            | `latest` logs every entity as static: the browser holds one value per entity, so its memory stays bounded and the page opens on the current map. `changes` keeps a timeline for debugging, and the browser's store then grows with the session. The occupancy grid is static in both modes.                                                               |
| `SCENE_OBJECT_MEMORY_ENABLED`                                                              | `true`                                                                                                              | enable the object snapshot DB backing the map UI's Save/Load (boot warm-restore only under `SCENE_RESTORE_ON_START`)                                                                                                                                                                                                                                      |
| `SCENE_OBJECT_MEMORY_DB`                                                                   | `/data/robonix/scene_memory/objects.db`                                                                             | milvus-lite DB path (inside container; host-mounted via `rbnx-build/data/robonix`)                                                                                                                                                                                                                                                                        |
| `SCENE_MAP_ID`                                                                             | `default`                                                                                                           | FALLBACK map binding: mapping's latched `robonix/service/map/lifecycle` broadcast wins when present at startup; this env (below manifest `map_id`) applies when mapping isn't up yet (normal full-boot order) or doesn't broadcast                                                                                                                        |
| `SCENE_MAP_BINDING_WAIT_S`                                                                 | `3.0`                                                                                                               | how long the startup probe waits for the lifecycle contract to appear on atlas before falling back to static binding; `0` disables the probe                                                                                                                                                                                                              |
| `SCENE_ANNOTATIONS_DIR`                                                                    | `/data/robonix/scene_annotations`                                                                                   | per-map JSON files holding user annotations (rooms / POIs); host-mounted like the object DB                                                                                                                                                                                                                                                               |
| `VLM_REASONING_EFFORT`                                                                     | \`\` (unset)                                                                                                        | opt-in, forwarded to all scene VLM/LLM calls (relation inference + VLM perception): `minimal`\|`low`\|`medium`\|`high`. **Unset → the field is omitted**, so non-reasoning models and strict endpoints are unaffected. Set `minimal` (= no thinking) to keep a reasoning `VLM_MODEL` (e.g. `doubao-seed-2-1-pro`) answering in ~2 s instead of timing out |
| `SCENE_PROFILE`                                                                            | `lite`                                                                                                              | perception profile when the manifest does not set `perception.profile` (`lite` / `full` / `annotate`)                                                                                                                                                                                                                                                     |
| `SCENE_PERCEPTION_BACKEND`                                                                 | `concept_graphs`                                                                                                    | perception backend when the manifest does not set `perception.backend` (`concept_graphs` / `dualmap`)                                                                                                                                                                                                                                                     |
| `SCENE_DUALMAP_CLASSES`                                                                    | (unset)                                                                                                             | host file with one YOLO-World class name per line for the DualMap backend; `start.sh` mounts it read-only. The manifest's `perception.dualmap.classes` list takes precedence. The AIBOX NPU bundle ships one as `classes.txt` next to the graphs, and the split deployment points this variable there                                                     |
| `SCENE_DUALMAP_ROOT`                                                                       | `/opt/dualmap`                                                                                                      | DualMap checkout inside the container (`docker/Dockerfile.dualmap` puts it there)                                                                                                                                                                                                                                                                         |
| `SCENE_DUALMAP_NPU_DIR`                                                                    | (unset)                                                                                                             | enables the AIBOX RKNPU3 path; the directory must contain the YOLO-World, MobileSAM encoder and decoder, and CLIP image RKNN graphs plus `npu_meta.json` and `classes.txt`, as listed in the `Scene NPU models` section of `examples/webots-aibox/README.md`                                                                                              |
| `SCENE_DUALMAP_CLIP_WEIGHTS`                                                               | required for NPU mode                                                                                               | OpenAI ViT-B/32 checkpoint for the CPU text tower                                                                                                                                                                                                                                                                                                         |
| `ROBONIX_SCENE_IMAGE`                                                                      | `robonix-scene`                                                                                                     | image `start.sh` runs; use `robonix-scene-dualmap` for the DualMap backend                                                                                                                                                                                                                                                                                |

## Object memory (Save/Load snapshots)

When `SCENE_OBJECT_MEMORY_ENABLED` is on, scene keeps an embedded milvus-lite DB (`SCENE_OBJECT_MEMORY_DB`) for its stable objects. By default a boot starts a **fresh live session** that is never persisted; objects reach the DB only when the operator **saves a map** in the map UI, which snapshots the live registry together with the spatial artifact, and come back only when that map is **loaded** (see "Map library" below for the epoch rules). Each row carries a caption vector embedded with the open_clip text encoder already loaded for perception when it matches the collection dimension. Incompatible dimensions or non-finite vectors use a placeholder, preserving object geometry and labels. These persisted vectors are not used by current mapping or object lookup. Future vector search must validate the embedding model and dimension first. The DB is scene-owned — a separate file/process from `services/memsearch`'s DB — and lives under the host-mounted `/data/robonix`, which also makes the scene-graph JSON caches survive boots.

Persistence is partitioned by the map binding: an object's pose is only meaningful in the `map` frame of the SLAM map it was observed on, so restore loads exactly the current map's objects and never mixes two maps. The same `object_id` may exist on different maps without colliding.

Saving a named map under another id writes a snapshot without changing the active map binding. Its annotations and object photos are copied to the snapshot; the live partitions remain available. Load the saved map to activate it before deleting the original. Same-map updates and the first save of an ephemeral session retain their existing behavior.

The binding itself (`scene_service/map_binding.py`) is learned at startup with this precedence: mapping's latched `robonix/service/map/lifecycle` broadcast (`{map_id, mode, generation}` — the authoritative map identity, probed for `SCENE_MAP_BINDING_WAIT_S`) → manifest `config.map_id` → `SCENE_MAP_ID` env → `"default"`. The broadcast needs the generated `map` interface package (`rbnx codegen --ros2` → colcon overlay, built by `scripts/build.sh`, sourced by the container entrypoint or Native start script); Native builds the overlay with its selected Python interpreter and checks ROS message type support. Without the overlay, Scene falls back to static binding with a warning. At runtime the lifecycle watcher clears derived objects after a map-frame epoch change and marks annotations stale. If mapping switches to a different named map outside Scene, it clears mis-anchored objects and blocks Save until an explicit Load restores a coherent binding.

## User annotations (rooms / POIs)

Scene also stores **user-authored** semantics: annotations the user draws on the map canvas — a `room` (named polygon) or a `poi` (named point, optional heading; model-ready, no UI yet). They live on the same foundation as perceived objects: coordinates are map-frame meters, storage partitions by the map binding's `map_id`, and validity follows mapping's `generation` epoch. Unlike perceived objects they are user assets: a map rebuild (reset / re-mapping) never deletes them — they are flagged `stale` (with a reason) for the user to confirm ("still valid" clears the flag) or redraw (new geometry is authored against the current frame, so redrawing also clears it).

Storage is one JSON file per map under `SCENE_ANNOTATIONS_DIR` (`<map_id>.json`, atomic writes, no vectors — deliberately not in the milvus object DB). CRUD goes through the web server's REST API (same trust domain as the rest of this LAN debug/UI server — no auth):

| Route                          | Body                                         | Returns                                |
| ------------------------------ | -------------------------------------------- | -------------------------------------- |
| `GET /api/annotations`         | —                                            | `{ok, annotations: [...]}`             |
| `POST /api/annotations`        | `{kind, name, points, theta?}`               | `{ok, annotation}` (with generated id) |
| `PUT /api/annotations/{id}`    | any of `{name, points, theta, stale: false}` | `{ok, annotation}`                     |
| `DELETE /api/annotations/{id}` | —                                            | `{ok}`                                 |

Errors: `400` invalid fields (unknown kind, room polygon < 3 points, poi ≠ 1 point, non-finite numbers, `theta` on a room — headings are poi-only), `404` unknown id, `503` store unavailable — those carry `{ok: false, detail}`; a store write failure (e.g. disk full) surfaces as a plain `500` because the edit was not saved. On `PUT`, `theta: null` (or absent) means "keep the current heading" — a set heading can be changed but not cleared (deliberate until the poi UI lands). `points` are `[[x, y], ...]` map-frame meters. **This shape is the contract any frontend builds on; treat changes as breaking.** The full annotation list also rides along in `GET /api/state` (field `annotations`, next to `map_binding`) so map pages get everything in one poll. Pilot reaches regions through `list_regions` and `goal_region` (see below).

## Capabilities exposed

| Contract                                      | Tool name                | What it does                                                                                            |
| --------------------------------------------- | ------------------------ | ------------------------------------------------------------------------------------------------------- |
| `robonix/system/scene/list_objects`           | `list_objects`           | Flat list of every currently-tracked object (id, label, x,y,z, last_seen). LLM filters client-side.     |
| `robonix/system/scene/list_regions`           | `list_regions`           | Room regions only, with stable IDs accepted by `goal_region`, polygon geometry, and staleness metadata. |
| `robonix/system/scene/get_robot_context`      | `get_robot_context`      | One coherent robot pose, room/area containment, and nearby-object snapshot.                             |
| `robonix/system/scene/goal_near`              | `goal_near`              | Footprint-safe approach pose near a registered object. Pass to `navigation/navigate`.                   |
| `robonix/system/scene/goal_region`            | `goal_region`            | Footprint-safe pose inside a region annotation.                                                         |
| `robonix/system/scene/goal_room`              | `goal_room`              | Deprecated alias of `goal_region`.                                                                      |
| `robonix/system/scene/find`                   | `find`                   | Resolve a description to candidate objects, or say they are ambiguous and what would tell them apart.   |
| `robonix/system/scene/get_scene_graph`        | `get_scene_graph`        | Current semantic graph nodes and relation edges.                                                        |
| `robonix/system/scene/get_object_context`     | `get_object_context`     | One object's graph context plus nearby objects and directly related edges.                              |
| `robonix/system/scene/list_relations`         | `list_relations`         | Relation edges, optionally filtered by relation type.                                                   |
| `robonix/system/scene/update_object_label`    | `update_object_label`    | Sticky label correction for one derived object.                                                         |
| `robonix/system/scene/update_object_geometry` | `update_object_geometry` | Replace one derived object's pose and bounding box.                                                     |
| `robonix/system/scene/delete_object`          | `delete_object`          | Delete one incorrect derived object.                                                                    |
| `robonix/system/scene/flush_objects`          | `flush_objects`          | Clear all derived objects; the robot and annotations stay.                                              |

These are MCP-only (transport=mcp). Schemas auto-derive from the IDL via `robonix-api`'s `@mcp_contract`. The MCP port is picked at startup and registered with Atlas; Scene logs it as `MCP HTTP serving on <host>:<port>`.

Scene uses Atlas `connect_channel` for ROS 2 observations and map lifecycle, gRPC map operations, and the Soma footprint. For ROS 2 observations, Atlas supplies the provider's QoS and the contract supplies the message type. Scene requests latched occupancy grids and applies best-effort QoS to camera and lidar inputs when the provider has no QoS declaration.

Both goal tools use the polygon from `robonix/system/soma/footprint`. Until Soma publishes valid geometry, they fail closed with `Soma footprint unavailable`; Scene never substitutes a simulator-sized disc. The web state exposes the same polygon as `robot_footprint`.

```bash
curl -s http://127.0.0.1:<mcp-port>/mcp/ -H "Content-Type: application/json" \
     -H "Accept: application/json, text/event-stream" \
     -d '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{
         "name":"list_objects","arguments":{}}}'
```

## Web UI quick tour

- `/` — combined 3-column layout (default): 2D map · 3D scene · cam stack
- `/user` — **end-user map page**: SLAM map + room annotations (draw a polygon, name it, rename / delete / confirm-stale) with a lightweight object overlay; the debug pages above are untouched by it
- `/2d` — only the 2D top-down map
- `/3d` — only the 3D point clouds + bboxes
- `/cam` — only the camera stack: live RGB on top, live depth below
- `/api/state` — JSON: registry + relations + occupancy PNG + robot pose + user annotations + map binding
- `/api/objects3d` — JSON: per-object pcd + 8 bbox corners + CLIP class
- `/api/camera` — JSON: latest RGB + depth as base64 PNGs (5 Hz polling)
- `/api/annotations` — user annotation CRUD (see "User annotations" above)

The 3D viz draws the OccupancyGrid as a translucent floor plane at z = -0.01 (so you can read room geometry under the point clouds), each detected object as a coloured pcd + yaw-rotated wireframe bbox + class label sprite, and the robot from the live Soma footprint exposed by `/api/state`. Until Soma geometry is available, the robot mesh, heading arrow, and label remain hidden.

After Scene stops and returns, an open map page reopens its Rerun frame when the state connection recovers. The surrounding object pane stays open while the new process republishes the scene into a new recording.

The cam panel shows the same RGB + depth frames the perception pipeline consumes. If detections look wrong, compare them to this feed. Depth is shown as a per-frame normalised grayscale (near = bright). Each tile shows the encoding + age of the latest sample; the meta line turns red once a stream has been silent for >2 s.

## Troubleshooting

**`/api/state` returns 500 with "Out of range float values are not JSON compliant"** — depth backprojection produced NaN/Inf. Should be caught by the snapshot finite-mask + final-guard; if it still hits, the camera's `K` may be wrong. Check the `primitive/camera/intrinsics` publisher (the `[scene] camera intrinsics from contract: …` startup log shows the K scene actually received).

**Scene container exits with status 139 (SIGSEGV)** — was the Open3D `get_oriented_bounding_box(robust=True)` qhull bug; replaced with numpy PCA. If you still see it, `faulthandler.enable(all_threads=True)` (already on in `service.py`) prints the C trace to docker logs.

**Robot pose in the web UI doesn't match rviz** — compare `/api/state`'s robot frame with the `header.frame_id` published by the selected `service/map/pose` or odometry provider. Scene withholds the robot pose when that source frame is absent instead of guessing a TF endpoint.

**Lots of duplicate objects across the room ("ghosting")** — lower `SCENE_CG_MERGE_THRESHOLD` (default 0.85). Or raise `SCENE_CG_MAX_MERGE_DIST_M` if you have very large objects (e.g. big tables) that span >1.5 m.

**One physical object shows as several same-class records** (e.g. one keyboard → three) — raise `SCENE_CG_SAME_CLASS_MERGE_DIST_M` so the lenient same-class proximity collapse folds them; `0` disables it.

**One fixture flickers between two class labels and splits into two records** (e.g. a desk as both `chair` and `table`) — lower `SCENE_CG_CROSS_CLASS_IOU_THRESH` / `SCENE_CG_CROSS_CLASS_OVERLAP_THRESH` so the class-agnostic collapse merges them, or set `SCENE_CG_MERGE_CLASS_GROUPS=chair,table,desk` to treat those labels as one merge bucket.

**Object set collapses (e.g. 9 → 1) within minutes** — a transient cleanup cull used to hard-delete records and reset `observation_count`. Records are now soft-evicted (`missing`) and re-bound by class+pose on re-detection within `SCENE_OBJECT_TTL_SEC`; raise it if objects briefly leave view longer than 30 s.

**"Desk" detected on the floor** — YOLO-World mask leaked past the object's footprint and the depth points are floor. Floor-noise filter already drops detections of falling-class types if `pcd.z_max < 0.30`; adjust the floor_classes list in `perception_concept_graphs.py` if your robot has a low desk.

**No detections firing** — usually a topic mismatch. Check `docker logs robonix_scene` for `auto-discover 'rgb' / 'depth'` lines; if missing, scene didn't find a cap on atlas advertising `robonix/primitive/camera/rgb` over ROS2. `rbnx caps` should list your camera primitive.

## Scope (what's NOT here)

- **No write contract.** No `IngestObservation`, no `UpdateTaskContext` on atlas/MCP — perception-wise, scene is a sink. (The web server's annotation REST is an internal UI API, not a capability contract.)
- **No subscribe-stream.** `SubscribeUpdates` doesn't fit MCP semantics. Pilot polls.
- **No episodic memory.** Long-term memory belongs to memory services, not scene.
- **No direct motion control.** `goal_near` returns an approach pose; navigation is performed by `robonix/service/navigation/navigate`.
- **No browser-side URDF renderer.** The 3D view uses Soma's navigation footprint rather than loading deployment mesh assets into the generic Scene container.

## Outdoor route maps

`/outdoor` shares the Scene host and port with the indoor viewer. The upper-left Indoor/Outdoor tabs change pages and library filters; loading a map remains explicit. Configure `map_providers.indoor` and `map_providers.outdoor` with the exact Atlas provider IDs of running services. Maps must have unique IDs across those providers; ambiguous ownership is rejected before modifying annotations.

Outdoor geometry, raw recordings and planning belong to `service-map-outdoor-rbnx`. Scene stores regions and POIs and waits for matching route map ID/version, without requiring an occupancy grid. The page supports capture/pause/resume/finish, explicit junction and overlap review, immutable revisions, gait/quality layers and bidirectional route preview. Occupancy-based semantic goal tools reject outdoor maps.

The map toolbar's satellite button fetches Esri World Imagery tiles for the route's bounding box (aligned via the map snapshot's WGS84 origin) and stitches them into a north-up JPEG. The first click downloads and caches the image beside the map sidecars (`<meta_dir>/satellite/`, keyed by hashes of map ID and version); later clicks reuse the cache, and a re-recorded map (new version) fetches fresh tiles. Requires outbound internet access; free tiles are for demo use, not redistribution.

Choose **Mark place**, click the map, and enter a name beside the point. Saved places display their names and persist with that map. In **View**, click a place to inspect its coordinates, rename or reposition it, delete it, or choose **Plan**. Editing uses the same name field; click the map to change the position before saving. In **Plan**, select a place on the map or under **Existing destinations**, then preview the route before confirming execution. Place destinations must be within 2 m of a surveyed road.

Temporary start and goal markers and route previews appear only in **Plan**. Switching tabs preserves the selection so planning can continue when returning.

For native ROS manual annotation without perception models, build with `bash scripts/build_annotate.sh` and select `package_manifest.annotate-native.yaml` in the deployment. Set `ROS_SETUP` for a nonstandard ROS installation. Keep `rbnx-build/data` persistent. The default web host is loopback; use SSH forwarding for access from a laptop. This profile uses `web_viewer: off` and the outdoor SVG page; the existing indoor Rerun deployment remains available.

Camera and Logs are shared by the Indoor and Outdoor tabs. Their links preserve `map_type` across navigation and editor frames; Outdoor hides the indoor 3D/2D viewer links. Switching pages never loads a map.

### Outdoor reference execution

Set `outdoor_navigation.provider_id` to the Atlas ID of the navigation service. Scene uses the central `navigation_outdoor` contracts. It needs no provider Python package, scripts or private HTTP server. `execution_enabled` defaults to false. `run_dir` holds idempotency records and diagnostics. Configure `policy.fixed_arrival_m` and `policy.float_arrival_m` for the deployment. If Scene manages the localization reference, set `localization_config_path` and `localization_provider_id` to the deployment's Driver config and ID.

New recorded maps follow confirmed road edges with ordered gait intervals; start and goal snap within 2 m of a measured road. Loading a map rebinds localization through its existing Driver using the saved origin, map ID and content version. Execution is blocked until the live reference matches. Execution replans from the fresh localized robot position, forwards the complete reference and its same-route gait intervals, and displays readiness, task and gait feedback. A map identity change invalidates previews. Cancellation remains pending until the navigation service reports a terminal state.

`chassis_provider_id` selects an optional operator interface. A control is shown only for fresh supported actions with a matching registered capability: `chassis/set_gait`, `chassis/set_mode` or `quadruped/posture`. The provider confirms the result. Navigation and heading calibration exclude manual control. Without a chassis provider, no manual controls appear. Heading calibration also requires the optional navigation `calibrate_heading` capability.

The navigation service stops before gait changes and waits for fresh confirmation; timeouts appear as failed tasks in Scene. Stairs segments pause local avoidance under the deployment policy, then restore it on flat sections. Capture and resume are refused during active navigation. These integrations require field validation.

### Outdoor localization and costmaps

The outdoor page shows IMU sample and attitude ages, serial status, localization and heading sources, and up to 20 recent interruption or recovery events. The localization service holds these events in memory. A resumed input stream does not establish heading accuracy or change navigation readiness.

The costmap tab overlays the global and local costmaps in `map` coordinates and polls global/local layers at most 2/5 times per second while open. Scene marks data older than three seconds as stale and omits overlays that need a stale transform. The navigation service exports `robonix/service/navigation_outdoor/costmap`. Scene reads the optional `navigation_outdoor/snapshot` capability for both layers and for the lidar cloud.

Outdoor Details shows live IMU yaw, RTK solution and receiver accuracy, fused 2σ uncertainty, and X/Y in the loaded map frame. Stale or unavailable measurements appear as unknown. The map library can rename a map for display without changing its ID, version, or localization reference. Outdoor maps are saved from the capture/merge page.

### Outdoor regression checks

From the repository root, run the Scene checks with the Python test dependencies installed. Node.js 22 runs the map interaction and polling tests without hardware.

```sh
python3 -m pytest -q system/scene/tests/test_outdoor.py system/scene/tests/test_outdoor_navigation.py system/scene/tests/test_satellite.py system/scene/tests/test_web_live_views.py
node --test system/scene/tests/outdoor*.test.cjs
```
