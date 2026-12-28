# Robonix Minecraft bot deployment

![Minecraft bot](assets/robot.jpg)

This bot uses a Forge client and Robonix to map, navigate and explore a Minecraft world.

This is a community integration and is not an official Mojang or Microsoft product.

## Supported versions

- Minecraft Java 1.20.4
- Forge 49.2.0
- Eclipse Temurin OpenJDK 17.0.19+10
- ROS 2 Jazzy with Fast DDS on the host
- Current `syswonder/robonix` development version

## Packages

All paths are relative to the Robonix source root. Both manifests require these packages in the same checkout before building.

| Package path                                              | Role                                                                |
| --------------------------------------------------------- | ------------------------------------------------------------------- |
| `robots/syswonder-minecraft-bot/primitives/minecraft_bot` | Forge client, sensors, motion, inventory and block interactions     |
| `services/mapping`                                        | RTAB-Map occupancy grid and pose from LaserScan, RGB-D and odometry |
| `services/navigation`                                     | Nav2 with the Minecraft costmap, controller and behavior tree       |
| `services/client_gateway`                                 | Manual control limits and RGB-D viewer link                         |
| `skills/explore`                                          | Frontier exploration with `frontier_greedy`                         |

## Prerequisites

Install Docker, a Rust toolchain, ROS 2 Jazzy, JDK 17, a Forge-compatible OpenGL environment, and Git. The bot also needs access to a Minecraft 1.20.4 server. NVIDIA unattended rendering additionally requires a usable NVIDIA driver and permission to start the configured Xorg display.

The default Nav2 container runs ROS 2 Humble. The plugin names in the navigation profile target that container. Use a trusted network for ROS 2 discovery.

## Quick start

### 1. Install Robonix

The following commands install the current `syswonder/robonix` development version. Skip this step when it is already installed and registered with `rbnx setup`.

```bash
git clone --branch dev --recursive https://github.com/syswonder/robonix.git
cd robonix
curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
make install
```

### 2. Configure the deployment

From the Robonix checkout root, run

```bash
pwd -P  # Use this absolute path for ROBONIX_SOURCE_PATH in .env
cd robots/syswonder-minecraft-bot
cp -n .env.example .env
```

Edit `.env` before continuing. At minimum, set `VLM_API_KEY`, point `JAVA17_HOME` at a Temurin 17 installation, set `MC_HOST` and `MC_PORT` to the Minecraft server, and ensure `ROBONIX_SOURCE_PATH` points to your Robonix source tree for all five packages.

Keep the provided ROS 2 Jazzy setup path on Ubuntu 24.04 (Python 3.12); if you run a different ROS 2 distribution (such as Ubuntu 26.04 with ROS 2 Lyrical), update `RBNX_MINECRAFT_ROS_SETUP` in `.env`. After a system Python upgrade, rebuild the package virtual environments before booting.

Set `RBNX_MINECRAFT_USE_NVIDIA=1` for rootless off-screen rendering alongside the local desktop. This requires the native Xorg binary and NVIDIA Xorg/GLX modules; it does not require sudo. An off-screen display is started automatically, or can be kept running with the primitive's `scripts/run-nvidia-display.sh`.

Load the environment and verify the runtime and package manifests. Resolve any errors before building.

```bash
set -a
. ./.env
set +a
"$JAVA17_HOME/bin/java" -version
test -f "$RBNX_MINECRAFT_ROS_SETUP"
(
  set -e
  for package in robots/syswonder-minecraft-bot/primitives/minecraft_bot \
    services/mapping services/navigation services/client_gateway skills/explore; do
    rbnx validate "$ROBONIX_SOURCE_PATH/$package"
  done
)
```

### 3. Build and start

Build and start the deployment from `robonix_manifest.yaml`:

```bash
rbnx build -f robonix_manifest.yaml
rbnx boot -f robonix_manifest.yaml
```

The build succeeds when its summary reports zero failed packages. The Forge client then joins `MC_HOST:MC_PORT`; the framebuffer viewer is available at `http://127.0.0.1:8765`, RTAB-Map web UI at `http://127.0.0.1:8091`, and Scene at `http://127.0.0.1:50107`.

### 4. Verify and stop

In another terminal with the same `.env` loaded, inspect the registered capabilities or start a chat session:

```bash
rbnx caps -v
rbnx chat
```

`rbnx chat` is optional. With the default `RBNX_MINECRAFT_CHAT_ENABLED=1`, an authorized server player can use `@bot <instruction>` directly in Minecraft. The bot acknowledges the request, reports throttled progress, and posts the final answer in server chat. Use `@bot stop` to cancel that player's active turn. On shared servers, configure `RBNX_MINECRAFT_CHAT_ALLOWED_PLAYERS` with comma-separated player UUIDs or exact names.

Press Ctrl-C in the boot terminal for an orderly lifecycle shutdown. If that terminal was lost, load `.env` and run:

```bash
rbnx shutdown -f robonix_manifest.yaml
```

## Local development

The local deployment uses the same packages and configuration as the default deployment. Its build and runtime files live under `deploy/local/rbnx-boot/`. Run one deployment at a time because both use the same ports. From the robot directory with the same environment loaded, run

```bash
rbnx build -f deploy/local/robonix_manifest.yaml
rbnx boot -f deploy/local/robonix_manifest.yaml
```

To stop it from another terminal, run

```bash
rbnx shutdown -f deploy/local/robonix_manifest.yaml
```

Both manifests use the files in `deploy/local/config/`. Each service container mounts only the active manifest directory, so the shared files must be inside both directory trees.

- `rtabmap_params.minecraft.yaml`: RTAB-Map occupancy-grid height band and registration parameters for the eye-height `minecraft_view_base` frame.
- `nav2_params.minecraft.yaml`: Nav2 frames, footprint tokens, 0.25 m costmaps, Rotation Shim + DWB controller settings, and velocity limits.
- `navigate_to_pose.minecraft.xml`: Nav2 behavior tree retaining a committed path per attempt with bounded clear/spin/back-up/wait recovery.

Run the manifest and configuration tests with Python 3 and PyYAML.

```bash
python3 -m unittest discover -s tests -v
```

## Acceptance checks

Before publishing a release, verify:

- the Minecraft client joins the selected world and the Mod command port is reachable only on loopback;
- RGB, depth, camera calibration, LiDAR, odometry, and exact block observations are available;
- the occupancy grid and map pose update while the player moves;
- navigation reaches a free goal and supports status and cancellation;
- exploration starts, reports status, expands the map, and cancels cleanly;
- inventory, supported block breaking, and supported item deposit succeed;
- addressed server chat reaches Liaison and returns progress/final text without running `rbnx chat`;
- Ctrl-C stops the client, viewer, primitive, services, skill, and system components without leaving their ports occupied.

Build and runtime logs are written under `rbnx-boot/logs/` and are intentionally ignored by Git.

## Provenance and license

This directory was migrated from [robot-syswonder-minecraft_bot](https://github.com/syswonder/robot-syswonder-minecraft_bot/tree/834cc97163fdb6326034f120bcc9b59923649078) at `834cc97`. The original deployment was extracted from `examples/minecraft-mod` in `syswonder/robonix` at commit `e30b99b4ca606d5a3463e9c42d7df2de81d680c4`. It is distributed under the [MulanPSL-2.0 license](../../LICENSE).
