# WowRobo Roboarm

Robonix deployment for a five-joint Koch follower arm, its gripper and an Orbbec Gemini 215 RGB-D camera. The robot-specific packages are roboarm_arm, orbbec_camera_roboarm and roboarm_grasp. Audio uses the shared primitive at ../../primitives/audio/alsa.

![WowRobo Roboarm](assets/robot.jpg)

## Dependencies

Use Linux with ROS 2 Humble, Python 3.10 or newer, colcon and Robonix installed from the same monorepo checkout. The source deployment was based on syswonder/robot-wowrobo-roboarm at 6d566584506d4b733568d5f2f381d0a7e162761d. This migration requires regression testing on the merged dev commit.

- LeRobot 0.3.4, the version declared by the removed vendor copy: https://github.com/huggingface/lerobot. Install lerobot[dynamixel]==0.3.4 using the package requirements. No upstream source or demonstration datasets are included. An external source checkout can be selected with LEROBOT_SRC or the existing lerobot_src configuration field.
- Orbbec Python SDK 2.0.13: https://github.com/orbbec/pyorbbecsdk/releases/tag/v2.0.13. Install the official wheel matching the host Python and architecture before installing requirements. Follow the vendor udev setup instructions for USB access. Import name: pyorbbecsdk.
- MobileSAM: https://github.com/ChaoningZhang/MobileSAM at f706ad9c4eb7f219c00d9050e46328518ffb65d2, Tiny-ViT (vit_t). Its code is installed externally from the pinned requirement. Its checkpoint is an external asset.
- YOLO block checkpoint: v1, trained with Ultralytics 8.3.203 according to its metadata. See config/assets.json for its source, exact size and SHA-256. The checkpoint declares AGPL-3.0; deployment code retains its own declared license.

The local camera adapter retains the source deployment's RGB, depth, intrinsics, extrinsics and snapshot interfaces, along with HTTP MJPEG support. Parity with the shared Orbbec primitive has not been established; replacing this adapter requires a separate device validation.

## Build and run

From the monorepo root, with ROS and the selected Python environment available:

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
cd robots/wowrobo-roboarm
python3 -m pip install /path/to/official/pyorbbecsdk-2.0.13.whl
python3 -m pip install -r requirements.txt -e "$(rbnx path robonix-api)"
python3 scripts/fetch_models.py
rbnx build -f "$PWD/robonix_manifest.yaml"
rbnx boot -f "$PWD/robonix_manifest.yaml"
```

Replace the example wheel path with the downloaded wheel's actual filename. Before fetching, fill the approved Hub URLs in config/assets.json. The installer caches files under ROBONIX_ASSETS_CACHE or ~/.cache/robonix/assets, checks size and SHA-256 on every use, and installs them under the ignored skill model directory. For offline installation, pass --source-dir /path/to/downloaded-assets; filenames must match config/assets.json.

Review the serial_port, arm_offset and camera settings in robonix_manifest.yaml for the actual cell. The preserved deployment moves the arm home on activation. Do not run standalone tools while the deployment owns the serial port. Preserve the robot's own calibration when moving between hosts.

The grasp settings and Chinese instruction labels live in skills/roboarm_grasp/config/config_zh.yaml; prompts are in prompts_zh.toml. Package instance names and calibration values are preserved. Set VLM_BASE_URL, VLM_API_KEY and VLM_MODEL for Pilot; the grasp client also accepts LLM_BASE_URL, LLM_API_KEY and LLM_MODEL, falling back to their VLM equivalents. No endpoint or key is bundled. YOLO is the default instruction detection backend; MobileSAM refines detections when using the LLM backend.

## Verification

```bash
python3 -m unittest discover -s tests -v
python3 -m unittest discover -s primitives/orbbec_camera_roboarm/tests -v
rbnx caps -v
```

After merging, build from the merged commit on the target Linux host. Check roboarm_arm, orbbec_camera_roboarm and roboarm_grasp in Atlas, measured joint feedback, RGB/depth timestamps and calibration. Test limit rejection, disconnection, stopping and one supervised grasp before normal operation. Hardware, ROS graph and motion tests have not been run as part of this Windows preparation.

The small hand-eye .npy files, motor calibration JSON and text URDFs are device data retained from the source snapshot. Models, datasets, SDK source, build output and extra promotional material are excluded. See tools/README.md for calibration commands.
