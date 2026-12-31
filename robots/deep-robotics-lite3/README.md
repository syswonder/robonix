# Deep Robotics Lite3

![Lite3](assets/robot.jpg)

The default deployment targets a Jetson Orin Nano with ROS 2 Humble, Zenoh, a MID-360, an Orbbec Gemini 330 series camera and a Lite3 motion host. The separate simulation deployment targets Linux x86-64 with MuJoCo.

## Hardware

From the Robonix checkout initialize the interface submodules and set up the CLI. Use a shell with the Jetson ROS dependencies and the Robonix Python API.

```bash
git submodule update --init -- capabilities/lib
rbnx setup "$PWD"
cd robots/deep-robotics-lite3
cp -n .env.example .env
./build.sh --mode hardware
```

Set the VLM variables in the ignored .env file before boot. Check the host and sensor addresses in robonix_manifest.yaml, UDP feedback port 43897, motion host port 43893, ROS domain, sensor profiles and the fixed transforms in urdf/Lite3.orbbec.urdf. Set SCENE_NATIVE_PYTHON in the environment if a separate Scene interpreter is required. Keep the audio bridge on a trusted network. The only external package checkouts are [pcld2lscan](https://github.com/syswonder/service-pcld2lscan-rbnx) and [find_object](https://github.com/syswonder/skill-find-object-rbnx), both on main.

The default localization profile expects a saved slam_test map under maps/ in this directory. Point that directory at your existing map store or set MAPPING_MAPS_DIR in the manifest. Keep SCENE_MAP_ID and mapping.config.map_id in sync. For a new site select mapping mode first. Allow automatic initial localization on reload. Check the position and heading on site if multiple candidates are returned.

The hardware launcher defaults to `$HOME/.robonix/scene/objects.db` for Scene object memory. Set `SCENE_OBJECT_MEMORY_DB` in `.env` to a separate writable file if a previous Milvus installation used a directory at that path. A new file starts with empty object memory and leaves the old data unchanged.

Boot activates hardware and exposes navigation. Review the [chassis limitations](../../primitives/chassis/deep_robotics_lite3/README.md) and verify an independent stop mechanism before running ./start.sh --mode hardware. Use ./stop.sh --mode hardware to shut down. Never run both modes together.

Soma loads soma.orbbec.yaml. The shared robot_description package is the only hardware model publisher. The calibrated hardware and simulation URDFs share the four BSD-3-Clause meshes from [DeepRoboticsLab via the Lite3 description package](https://github.com/syswonder/primitive-deep_robotics-lite3_description/tree/66e852d777698475e31db72d5db56c0cedbc20dc/deep_robotics_model/Lite3/Lite3_urdf). See [the model license](urdf/LICENSE.txt). No legacy publisher is needed.

## Simulation

Use Docker Compose v2, a readable /dev/dri/renderD128, Node.js 20+, npm and the Robonix ROS base images. Set LITE3_VENDOR_DIR to a dedicated checkout of [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy) at 1c4a8f14c9c531903fa5a26783e3f9b99d1039d9 and initialize the model submodule with `git submodule update --init third_party/deep_robotics_model`. At that revision a bare `git submodule update --init` stops with `No url found for submodule path 'third_party/Lite3_MotionSDK/URDF' in .gitmodules` and leaves the model directory empty. The reference [model](https://github.com/DeepRoboticsLab/deep_robotics_model) revision is b452a1f404d37155400242f18e454fed8bcc51b8. The build patches these external checkouts.

From this directory run deploy/simulation/fetch-assets.sh to fetch the [viewer, scenes and patches](https://github.com/syswonder/robot-deep_robotics-lite3/tree/c47dc8b6e35e441338eae50dabdd727311ad9343/sim) at c47dc8b6e35e441338eae50dabdd727311ad9343. Alternatively pass a local source checkout as its sole argument. The script checks the Git tar archive against SHA-256 01af00523736fd48635ae6de7089afa1173585ee484c2d6106fad12d826f8bb1 and extracts web3d and patches under deploy/simulation/.cache/. The default environment is scenesmith_house_187. Supply the saved lite3_house_manual_v1 map in maps/ or switch the simulation manifest to mapping mode before first boot.

```bash
./build.sh --mode simulation
./start.sh --mode simulation --viewer web
./stop.sh --mode simulation
```

Simulation uses deploy/simulation/robonix_manifest.yaml, domain 42 and Fast DDS. The bridge provides synthetic camera and lidar streams. The chassis backend uses ROS topics in the container and requires no motion host address.

## Robonix Client

Both deployments start [Client Gateway](../../services/client_gateway/README.md) on `127.0.0.1:7870`. Run `robonix-client --robot-host 127.0.0.1` on the deployment host after boot.

Simulation runs Gateway inside the Lite3 container and enables bounded velocity and step commands for `lite3_quadruped`. Run `./build.sh --mode simulation` to install the Gateway dependencies. Hardware uses the host ROS 2 environment and leaves Gateway chassis controls locked.
