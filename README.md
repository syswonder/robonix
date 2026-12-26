<p align="center">
  <img src="images/robonix-logo.svg" alt="Robonix" width="420" />
</p>

<h3 align="center">Robonix — An Agentic Operating System for Embodied AI</h3>

<p align="center">
  <em>A system substrate for building embodied intelligence across heterogeneous robots.</em>
</p>

<p align="center">
  <a href="https://robonix.ai"><b>robonix.ai</b></a>
  &nbsp;·&nbsp;
  <a href="https://book.robonix.ai/">Documentation</a>
  &nbsp;·&nbsp;
  <a href="https://packages.robonix.ai/">Package catalog</a>
  &nbsp;·&nbsp;
  <a href="#quick-start">Quick start</a>
</p>

<p align="center">
  <a href="https://github.com/syswonder/robonix/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-MulanPSL--2.0-red" alt="License" /></a>
  <img src="https://img.shields.io/github/languages/code-size/syswonder/robonix?color=green" alt="Code size" />
  <img src="https://img.shields.io/github/repo-size/syswonder/robonix?color=lightgray" alt="Repo size" />
  <img src="https://img.shields.io/github/languages/top/syswonder/robonix?color=orange" alt="Top language" />
  <a href="https://packages.robonix.ai/packages/"><img src="https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fpackages.robonix.ai%2Fapi%2Fv1%2Fpackages&query=%24.packages.length&label=Robonix%20packages&color=0f766e" alt="Robonix packages" /></a>
  <a href="#supported-robots"><img src="https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fpackages.robonix.ai%2Fapi%2Fv1%2Frobots&query=%24.robots.length&label=Robot%20deployments&color=2563eb" alt="Published robot deployments" /></a>
</p>
<br />

**Robonix** is a general-purpose agentic operating system designed for embodied artificial intelligence. It employs large language models (LLMs) and vision-language models (VLMs) to convert natural-language tasks into Robot Task Description Language (RTDL) programs, which are then executed to complete the specified tasks. The primary advantages of Robonix include the following:

- **(1) Hardware–software decoupling.** Robonix utilizes layered capability abstractions *(Task, Skill, Service, Primitive)* to separate software functionality from robot-specific hardware. These abstractions establish standard interface definition language (IDL) interfaces, enabling the reuse of compatible primitives, services, and skills across different robotic platforms.
- **(2) Adaptability to diverse user tasks, robot capabilities, and environments.** Robonix leverages LLMs and VLMs to generate *RTDL programs* tailored to each user's task, the robot's capabilities, registered skills, environmental conditions, and body state. This approach enables Robonix to accommodate a wide range of natural language tasks, robotic hardware, and operational environments.
- **(3) Observable and verifiable execution.** Robonix explicitly represents the model's program in RTDL, allowing for inspection of its structure. The system performs program validation prior to execution and can verify specified outcomes upon completion.

## Design of Robonix

<p align="center">
  <img src="images/robonix-architecture.svg" alt="Robonix architecture" width="95%" />
</p>
<p align="center"><em>Figure 1. The architecture of Robonix.</em></p>

Figure 1 illustrates the overall architecture of Robonix. The user interacts with **Liaison**, which verifies the user with **Keystone**. Liaison delegates the **task** to **Pilot**. The model orchestrates skills and services for the task by writing an **RTDL program**; Pilot checks it and forwards it to **Executor**. **Sentinel** monitors Executor, while **Scene** keeps the semantic map (objects and their relations) and the spatial map of the outer world. Custom services sit beside Scene: navigation, SLAM mapping, object detection, grasp-pose estimation, motion planning, memory, and more from the [package catalog](https://packages.robonix.ai/packages/). **Atlas**, **Nexus**, **Chronos**, **Scribe**, and **Vitals** provide the capability catalog, messaging, time, logging, and health that the rest build on. At the bottom, **Soma** is the body abstraction. A URDF gives the body's geometry and coordinate frames; a YAML body description gives its component tree (base, arm, gripper, camera) and the **primitive** capabilities each component provides. On the right, the **skill library** holds skills such as picking, handing over an item, pouring, and folding, often vision-language-action (VLA) models; skills can be learned in a simulator such as [Webots](https://cyberbotics.com/), [MuJoCo](https://mujoco.org/), or [Isaac Sim](https://developer.nvidia.com/isaac/sim) and then deployed to real robots through Robonix. Where it meets Soma sit the preset skills the vendor ships with the body, such as a dance or a backflip.

| Abstraction   | Definition                                                                                                            |
| ------------- | --------------------------------------------------------------------------------------------------------------------- |
| **primitive** | A single hardware function — sensing or actuation — behind a software interface.                                      |
| **service**   | Reusable software that implements a Robonix interface, such as planning, execution, interaction and scene management. |
| **skill**     | A learned model or an algorithmic procedure, packaged as a reusable executable unit.                                  |
| **task**      | A goal, its constraints, and the conditions that count as completion.                                                 |

Each primitive, service, and skill specifies its offerings in a versioned contract and registers with [Atlas](system/atlas/) at startup. Callers bind to the contract rather than the underlying implementation, enabling task transfer to another body and allowing implementations to be replaced without modifying callers.

The [System Architecture](#system-architecture) section lists every component.

## Quick Start

Robonix runs on the robot. It can be installed and managed through Robonix Console, a web console on the robot, or built from source and run with the `rbnx` command-line interface (CLI). Tasks are given through [Robonix Client](https://github.com/syswonder/robonix-client) on your computer or Android phone.

### Robonix Console

The steps below run the TIAGo robot in the Webots simulator and give it a first task from your own computer or phone. The simulator runs on a Linux computer that plays the role of the robot: Ubuntu 22.04 (x86_64 or aarch64), with Docker installed. The user who runs the installer must be able to run `docker` without `sudo` (for example, as a member of the `docker` group), because the simulator is started as that user. Below, `ROBOT_IP` stands for an address at which your computer or phone can reach the robot computer, such as a LAN or VPN address; once Robonix Console is installed, its **Overview** page lists the robot's addresses under **Robot Host**.

#### Set up the robot

On the robot computer, in a terminal, as a regular user:

```bash
curl -fsSL https://hub.robonix.ai/install | bash
```

The installer installs Robonix and Robonix Console. It asks for the model that Pilot, the Robonix planner, uses to plan tasks: an OpenAI-compatible endpoint URL, an API key, and a model name.

#### Use Robonix Console

1. In a browser on the robot computer, open `http://127.0.0.1:4880` and sign in with a [Robonix Hub](https://hub.robonix.ai/) account. From another computer, first run `ssh -N -L 4880:127.0.0.1:4880 USER@ROBOT_IP` there.

2. On the **Overview** page of Robonix Console, click **Choose a robot configuration**, select **PAL Robotics TIAGo**, and click **Create deployment**.

3. On the same page, click **Boot hooks**, enter the two commands below, and click **Save**:

   | Field       | Command                      |
   | ----------- | ---------------------------- |
   | Before boot | `bash sim/start.sh --detach` |
   | After exit  | `bash sim/stop.sh`           |

4. On the same page, click **Allow other machines** and confirm, so that Robonix Client can connect from your computer or phone. Use this only on a trusted network.

5. Click **Start**. The first start builds the simulator and takes several minutes; **View run logs** shows the progress.

#### Use Robonix Client

Robonix Client is the operator's app: it gives the robot tasks by text or voice, shows the plan and each capability call as the robot carries it out, and displays the robot's camera view, health, and logs. It runs on a computer or a phone that can reach the robot at `ROBOT_IP`.

To give tasks from a computer, first install [uv](https://docs.astral.sh/uv/getting-started/installation/), which also provides the Python that Robonix Client needs:

```bash
# Linux or macOS
curl -LsSf https://astral.sh/uv/install.sh | sh
```

```powershell
# Windows (PowerShell)
powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
```

Open a new terminal, then install Robonix Client and start it with the robot's address:

```bash
uv tool install --python 3.11 git+https://github.com/syswonder/robonix-client.git
robonix-client --robot-host ROBOT_IP
```

Open `http://127.0.0.1:7860` on that computer.

To give tasks from a phone, Robonix Client is currently available for Android 8.0 or later. Install the APK from the [latest release](https://github.com/syswonder/robonix-client-android/releases/latest), enter `ROBOT_IP` as **Robot Host** in **Settings**, and tap **Save** and connect.

Once the client reaches the robot, it shows **Connected**. Send `Turn left 90 degrees, take a photo, and describe what you see`. TIAGo turns in the simulator, the reply describes what the camera sees, and the RTDL tree shows the `navigate` and `snapshot` calls.

#### Other setups

- **A real robot**: run the installer on the robot and install its robot configuration from the catalog instead of TIAGo.
- **Change the planning model**: the model entered during installation is kept on the **Settings** page of Robonix Console under **Robot variables**, as **VLM endpoint URL**, **VLM key**, and **VLM model**. Change it there and restart Robonix.

### Command line

#### Prerequisites

Install these from their own documentation first — Robonix does not provide or install them for you.

| Tool                         | Why it is needed                                                                                                            | Install                                                                                                        |
| ---------------------------- | --------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| **Rust** (stable)            | Most components are Rust; `make install` builds them with cargo                                                             | [rustup.rs](https://rustup.rs/)                                                                                |
| **uv**                       | Resolves and runs the Python workspace — services and primitives                                                            | [docs.astral.sh/uv](https://docs.astral.sh/uv/getting-started/installation/)                                   |
| **Docker**                   | Runs the Webots simulator stack, and any capability provider you choose to containerise                                     | [docs.docker.com](https://docs.docker.com/engine/install/)                                                     |
| **NVIDIA Container Toolkit** | Only on a machine with an NVIDIA GPU: Scene then runs its detector in a container with `--gpus all`, which fails without it | [docs.nvidia.com](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) |
| **System packages**          | A C toolchain, `pkg-config` and OpenSSL headers for the Rust build, and ALSA's `arecord`/`aplay` for the audio driver       | `sudo apt install build-essential pkg-config libssl-dev git curl alsa-utils`                                   |

Rust and uv install into your home directory, so put them on `PATH` before continuing:

```bash
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
```

#### Install Robonix

```bash
git clone --recursive https://github.com/syswonder/robonix.git
cd robonix
make install
```

This builds the Rust components and the `rbnx` command-line interface (CLI) into `~/.cargo/bin`. See [Host Platforms](#host-platforms) for what is regularly tested.

Start the Webots simulator in one terminal:

```bash
export DISPLAY=:0
bash robots/pal-tiago/deploy/webots/sim/start.sh
```

Boot Robonix in a second terminal with a supported VLM endpoint. Explicit `VLM_*` configuration speaks the OpenAI Chat Completions dialect; a deployment model catalog can also select Responses, Anthropic Messages or Gemini:

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export VLM_BASE_URL=https://api.openai.com/v1
export VLM_API_KEY=sk-...
export VLM_MODEL=your-model-name

cd robots/pal-tiago/deploy/webots
rbnx build
rbnx boot
```

Then run `rbnx chat` in a third terminal. Try `go to room 101`, `what can you see?`, or `explore the office`. See the [Getting Started guide](https://book.robonix.ai/getting-started/quickstart) for the complete walkthrough.

## Quick Development

The [Robonix package template](https://github.com/syswonder/template-rbnx) contains a mock primitive, a service, and a skill that boot without robot hardware:

```bash
git clone https://github.com/syswonder/template-rbnx.git
cd template-rbnx
cp .env.example .env
# Fill in the three VLM values in .env.
set -a; source .env; set +a
rbnx build
rbnx boot
```

Run `rbnx caps` to inspect the live providers, then try `rbnx chat` and ask the robot to say hello. Each example package keeps its manifest, `config.spec`, build/start scripts, implementation, and optional capability definitions in one directory. Start there, then follow the [package integration guide](https://book.robonix.ai/integration-guide/package-catalog) to publish a reusable package.

### AI-Native Development (DSH · Codex · Claude Code · Antigravity · Qoder · Trae)

Robonix 1.2 provides two dedicated developer toolchains under `syswonder` for both **physical robots** and **simulators**:

- **Robonix Plugin for DeepSeek Harness (DSH)** — [`syswonder/dsh-robonix-plugin`](https://github.com/syswonder/dsh-robonix-plugin): visual Develop / Robot / Sim / Target workbench inside DeepSeek Harness Desktop.
- **Universal AI Agent Kit (MCP + Skills)** — [`syswonder/robonix-agent-kit`](https://github.com/syswonder/robonix-agent-kit): zero-dependency stdio MCP server (`robonix-mcp`), `robonix-dev` skill, and one-command setup CLI for **Codex, Claude Code, Antigravity, Qoder, Trae, and Cursor**:

```bash
git clone https://github.com/syswonder/robonix-agent-kit.git
cd robonix-agent-kit

# Connect your daily AI coding agent to a real robot or local dev host in one command:
node bin/robonix-agent.js setup claude      --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
node bin/robonix-agent.js setup codex       --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
node bin/robonix-agent.js setup antigravity --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
node bin/robonix-agent.js setup qoder       --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
node bin/robonix-agent.js setup trae        --mode ssh --host <robot-or-dev-host> --project ~/robonix --atlas <robot-ip>:50051
```

This repository also bundles [`.agents/skills/robonix-dev/SKILL.md`](.agents/skills/robonix-dev/SKILL.md) so coding agents automatically know how to run `rbnx doctor`, inspect live Atlas providers & MCP tools (`rbnx inspect` / `rbnx tools`), filter Scribe logs, and hot-attach new skills to a running physical robot or simulator via `ROBONIX_ATLAS`. See the [AI Coding IDE & Agent Toolchain guide](https://book.robonix.ai/getting-started/ai-agent-ide).

## Supported Robots

[![robots](https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fpackages.robonix.ai%2Fapi%2Fv1%2Frobots&query=%24.robots.length&label=robots&color=2563eb)](https://packages.robonix.ai/robots/)

Robot bodies published to the catalog, with more on the way: wheeled, tracked, and quadruped bases, fixed and dual arms, standalone dexterous hands, a humanoid, and four simulated bodies. They span several vendors' chassis software development kits (SDKs), both versions of the Robot Operating System (ROS 1 and ROS 2), and both grippers and five-finger hands, while running the same components, capability contracts, and skills.

<table>
  <tr>
    <td align="center" width="16.6%"><a href="https://packages.robonix.ai/robots/robonix.robot.agilex.ranger_mini_v3/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.agilex.ranger_mini_v3-380.webp" width="160" alt="AgileX Ranger Mini v3" /><br /><sub><b>AgileX Ranger Mini v3</b></sub></a></td>
    <td align="center" width="16.6%"><a href="https://packages.robonix.ai/robots/robonix.robot.deep_robotics.lite3/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.deep_robotics.lite3-380.webp" width="160" alt="DEEP Robotics Lite3" /><br /><sub><b>DEEP Robotics Lite3</b></sub></a></td>
    <td align="center" width="16.6%"><a href="https://packages.robonix.ai/robots/robonix.robot.deep_robotics.lynx_s10/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.deep_robotics.lynx_s10-380.webp" width="160" alt="DEEP Robotics Lynx S10" /><br /><sub><b>DEEP Robotics Lynx S10</b></sub></a></td>
    <td align="center" width="16.6%"><a href="https://packages.robonix.ai/robots/robonix.robot.unitree.go2/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.unitree.go2-380.webp" width="160" alt="Unitree Go2" /><br /><sub><b>Unitree Go2</b></sub></a></td>
    <td align="center" width="16.6%"><a href="https://packages.robonix.ai/robots/robonix.robot.yobotics.y20w/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.yobotics.y20w-380.webp" width="160" alt="Yobotics Y20W" /><br /><sub><b>Yobotics Y20W</b></sub></a></td>
    <td align="center" width="16.6%"><a href="https://packages.robonix.ai/robots/robonix.robot.mirrorme.bpx/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.mirrorme.bpx-380.webp" width="160" alt="MirrorMe BPX" /><br /><sub><b>MirrorMe BPX</b></sub></a></td>
  </tr>
  <tr>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.wheeltec.r550/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.wheeltec.r550-380.webp" width="160" alt="WHEELTEC R550" /><br /><sub><b>WHEELTEC R550</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.yahboom.rosmaster_x3/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.yahboom.rosmaster_x3-380.webp" width="160" alt="Yahboom ROSMASTER X3" /><br /><sub><b>Yahboom ROSMASTER X3</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.hantewin.benben/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.hantewin.benben-380.webp" width="160" alt="Hantewin Benben" /><br /><sub><b>Hantewin Benben</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.beingbeyond.d1/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.beingbeyond.d1-380.webp" width="160" alt="BeingBeyond D1" /><br /><sub><b>BeingBeyond D1</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.agilex.dual_piper/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.agilex.dual_piper-380.webp" width="160" alt="AgileX Dual Piper" /><br /><sub><b>AgileX Dual Piper</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.wowrobo.roboarm/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.wowrobo.roboarm-380.webp" width="160" alt="WowRobo Roboarm" /><br /><sub><b>WowRobo Roboarm</b></sub></a></td>
  </tr>
  <tr>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.aubo.i5h/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.aubo.i5h-380.webp" width="160" alt="AUBO i5H" /><br /><sub><b>AUBO i5H</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.linkerbot.linker_hand_o6/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.linkerbot.linker_hand_o6-380.webp" width="160" alt="LinkerHand O6" /><br /><sub><b>LinkerHand O6</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.pal_robotics.tiago_webots/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.pal_robotics.tiago_webots-380.webp" width="160" alt="Webots TIAGo Lite (sim)" /><br /><sub><b>Webots TIAGo Lite (sim)</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.syswonder.minecraft_bot/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.syswonder.minecraft_bot-380.webp" width="160" alt="Minecraft Bot (sim)" /><br /><sub><b>Minecraft Bot (sim)</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.agilex.ranger_with_piper_mujoco/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.agilex.ranger_with_piper_mujoco-380.webp" width="160" alt="Ranger + Piper (sim)" /><br /><sub><b>Ranger + Piper (sim)</b></sub></a></td>
    <td align="center"><a href="https://packages.robonix.ai/robots/robonix.robot.unitree.go2_mujoco/"><img src="https://packages.robonix.ai/assets/previews/robonix.robot.unitree.go2_mujoco-380.webp" width="160" alt="Unitree Go2 (sim)" /><br /><sub><b>Unitree Go2 (sim)</b></sub></a></td>
  </tr>
</table>

<details>
<summary><b>Per-robot hardware and links</b></summary>

| Robot                   | Hardware                                                                                              | Maintainer                                          | Links                                                                                                                                                                     |
| ----------------------- | ----------------------------------------------------------------------------------------------------- | --------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| AgileX Ranger Mini v3   | Ranger Mini v3 chassis; Livox MID-360 lidar and IMU; RealSense D435i RGB-D; optional Piper arm; audio | syswonder                                           | [repo](https://github.com/syswonder/robot-agilex-ranger_mini_v3) · [catalog](https://packages.robonix.ai/robots/robonix.robot.agilex.ranger_mini_v3/)                     |
| DEEP Robotics Lite3     | Lite3 quadruped; Livox MID-360 lidar and IMU; Orbbec Gemini 330 RGB-D                                 | [Bunnycxk](https://github.com/Bunnycxk)             | [repo](https://github.com/syswonder/robot-deep_robotics-lite3) · [catalog](https://packages.robonix.ai/robots/robonix.robot.deep_robotics.lite3/)                         |
| DEEP Robotics Lynx S10  | Lynx S10 wheeled-quadruped over UDP; Orbbec Gemini 336L RGB-D; InternVLA navigation                   | [1mujue](https://github.com/1mujue)                 | [repo](https://github.com/syswonder/robot-deep_robotics-lynx_s10) · [catalog](https://packages.robonix.ai/robots/robonix.robot.deep_robotics.lynx_s10/)                   |
| Unitree Go2             | Go2 quadruped; onboard lidar, camera, IMU; audio bridge                                               | [Origamii520](https://github.com/Origamii520)       | [repo](https://github.com/syswonder/robot-unitree-go2) · [catalog](https://packages.robonix.ai/robots/robonix.robot.unitree.go2/)                                         |
| Yobotics Y20W           | Y20W chassis and posture; Livox MID-360 lidar; RealSense D435i RGB-D; speech                          | [chenx1118](https://github.com/chenx1118)           | [repo](https://github.com/chenx1118/robot-yobotics-y20w) · [catalog](https://packages.robonix.ai/robots/robonix.robot.yobotics.y20w/)                                     |
| MirrorMe BPX            | BPX quadruped; odometry; guarded stand and sit posture control                                        | [nonkr](https://github.com/nonkr)                   | [repo](https://github.com/mirrormerobotics/robot-mirrorme-bpx) · [catalog](https://packages.robonix.ai/robots/robonix.robot.mirrorme.bpx/)                                |
| WHEELTEC R550           | R550 tracked chassis and IMU; LSLIDAR N10P; Orbbec Astra S RGB-D                                      | [sherry-part](https://github.com/sherry-part)       | [repo](https://github.com/syswonder/robot-wheeltec-r550) · [catalog](https://packages.robonix.ai/robots/robonix.robot.wheeltec.r550/)                                     |
| Yahboom ROSMASTER X3    | Mecanum chassis on Jetson TX2 NX; RPLidar; guarded ROS 1 navigation                                   | [luoyg0831-a11y](https://github.com/luoyg0831-a11y) | [repo](https://github.com/luoyg0831-a11y/robot-yahboom-rosmaster-x3) · [catalog](https://packages.robonix.ai/robots/robonix.robot.yahboom.rosmaster_x3/)                  |
| Hantewin Benben         | Benben chassis; Livox MID-360 and LSLIDAR LakiBeam1; RealSense camera; audio                          | [Futaba19-c](https://github.com/Futaba19-c)         | [repo](https://github.com/syswonder/robot-hantewin-benben) · [catalog](https://packages.robonix.ai/robots/robonix.robot.hantewin.benben/)                                 |
| BeingBeyond D1          | Fixed-base 6-DOF arm; 2-DOF head; five-finger hand; head RGB-D; pick, place, stack, sort              | [Ciliphen](https://github.com/Ciliphen)             | [repo](https://github.com/syswonder/robot-beingbeyond-d1) · [catalog](https://packages.robonix.ai/robots/robonix.robot.beingbeyond.d1/)                                   |
| AgileX Dual Piper       | Two Piper arms and CAN grippers on separate buses; per-arm joint telemetry                            | syswonder                                           | [repo](https://github.com/syswonder/robot-agilex-dual-piper) · [catalog](https://packages.robonix.ai/robots/robonix.robot.agilex.dual_piper/)                             |
| WowRobo Roboarm         | Five-axis LeRobot Koch arm; Orbbec Gemini 215 RGB-D; audio                                            | [gaoyz1235](https://github.com/gaoyz1235)           | [repo](https://github.com/syswonder/robot-wowrobo-roboarm) · [catalog](https://packages.robonix.ai/robots/robonix.robot.wowrobo.roboarm/)                                 |
| AUBO i5H                | i5H six-axis collaborative arm over the official AUBO SDK; wave skill                                 | [gaoyz1235](https://github.com/gaoyz1235)           | [repo](https://github.com/syswonder/robot-aubo-i5h) · [catalog](https://packages.robonix.ai/robots/robonix.robot.aubo.i5h/)                                               |
| LinkerHand O6           | Standalone six-axis five-finger hand over CAN; gesture and finger-motion skills                       | [Ciliphen](https://github.com/Ciliphen)             | [repo](https://github.com/syswonder/robot-linkerbot-linker_hand_o6) · [catalog](https://packages.robonix.ai/robots/robonix.robot.linkerbot.linker_hand_o6/)               |
| Webots TIAGo Lite (sim) | Simulated differential-drive base; head RGB-D; Hokuyo lidar; audio                                    | syswonder                                           | [repo](https://github.com/syswonder/robot-pal_robotics-tiago_webots) · [catalog](https://packages.robonix.ai/robots/robonix.robot.pal_robotics.tiago_webots/)             |
| Minecraft Bot (sim)     | Minecraft player body; camera, chassis, world state, inventory, navigation                            | [ZZJJWarth](https://github.com/ZZJJWarth)           | [repo](https://github.com/syswonder/robot-syswonder-minecraft_bot) · [catalog](https://packages.robonix.ai/robots/robonix.robot.syswonder.minecraft_bot/)                 |
| Ranger + Piper (sim)    | MuJoCo Ranger Mini v3 and Piper; web or native viewer; mapping, navigation, manipulation              | syswonder                                           | [repo](https://github.com/syswonder/robot-agilex-ranger_with_piper_mujoco) · [catalog](https://packages.robonix.ai/robots/robonix.robot.agilex.ranger_with_piper_mujoco/) |
| Unitree Go2 (sim)       | MuJoCo Go2 quadruped; web or native viewer; exploration and semantic navigation                       | syswonder                                           | [repo](https://github.com/syswonder/robot-unitree-go2-mujoco) · [catalog](https://packages.robonix.ai/robots/robonix.robot.unitree.go2_mujoco/)                           |

</details>

Each deployment links the complete robot manifest and its primitive, service, and skill dependencies. Published deployment metadata does not replace the hardware-specific safety, commissioning, and acceptance gates documented by each repository. See the [robot catalog](https://packages.robonix.ai/robots/) for published integrations.

## Packages

Every robot above is assembled from packages, not written as one program. A package declares the capabilities it provides against the shared contracts, so what it offers does not depend on which body it was written for, and a deployment can swap one implementation for another without the layers above noticing.

[![packages](https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fpackages.robonix.ai%2Fapi%2Fv1%2Fpackages&query=%24.packages.length&label=packages&color=0f766e)](https://packages.robonix.ai/packages/)

Browse them in the [package catalog](https://packages.robonix.ai/packages/), or publish your own with the [package integration guide](https://book.robonix.ai/integration-guide/package-catalog).

## Host Platforms

The Rust components and the Python packages are written to stay portable across architectures; x86-64, arm64 (NVIDIA Jetson), and LoongArch64 are tested.

| Arch           | OS / Distribution                                                  | Status     |
| -------------- | ------------------------------------------------------------------ | ---------- |
| x86_64         | Ubuntu 22.04                                                       | ✅ Tested  |
| x86_64         | Debian 13                                                          | ✅ Tested  |
| arm64          | NVIDIA Jetson — JetPack 6.2 (L4T 36.4.3, Ubuntu 22.04)             | ✅ Tested  |
| LoongArch64    | Loongson 3A6000 + AMD Radeon 7900 XTX — Loong ArchLinux 2026.08.07 | ✅ Tested  |
| x86_64 / arm64 | Ubuntu 24.04 and newer                                             | 🚧 Planned |

> **Note (LoongArch64):** Robonix itself runs on the Loongson 3A6000 host, while the simulation platform (Webots) runs on a separate x86_64 machine with Ubuntu 22.04. The two machines are connected over Ethernet on the same local area network (LAN).

"Tested" means the full Robonix pipeline runs end-to-end on that platform — in simulation or on a real robot: voice & interaction, task execution, body movement, scene & mapping (semantic map + spatial map), navigation, and skill execution. Other Linux distributions will likely work but are not regularly verified.

Capability providers that use ROS 2 are built and tested against [ROS 2 Humble](https://docs.ros.org/en/humble/).

## System Architecture

Robonix ships the components below. Deployments add custom services from the [package catalog](https://packages.robonix.ai/packages/), such as navigation, SLAM mapping, object detection, grasp-pose estimation, motion planning with MoveIt, and memory.

| Component                        | Responsibility                                                                                                                                    |
| -------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| **[liaison](system/liaison/)**   | User input — text and voice                                                                                                                       |
| **[keystone](system/keystone/)** | Identity, configuration, and access policy                                                                                                        |
| **[pilot](system/pilot/)**       | Turns a task into an RTDL program with the model, and validates it                                                                                |
| **[executor](system/executor/)** | Runs the program, dispatching each call to its provider                                                                                           |
| **[sentinel](system/sentinel/)** | Decides whether a capability call is allowed                                                                                                      |
| **[scene](system/scene/)**       | The environment: a semantic map of objects and their relations, and a spatial map                                                                 |
| **[atlas](system/atlas/)**       | Capability catalog — every running provider and its contract                                                                                      |
| **[nexus](system/nexus/)**       | Communication over gRPC, the Model Context Protocol (MCP), and ROS 2                                                                              |
| **[chronos](system/chronos/)**   | One time source across sensors, actuators, and components                                                                                         |
| **[scribe](system/scribe/)**     | Structured logging                                                                                                                                |
| **[vitals](system/vitals/)**     | Onboard health: temperatures, voltage, joint motors                                                                                               |
| **[soma](system/soma/)**         | Body abstraction — URDF for geometry and frames, a YAML component tree with each component's primitive capabilities, and the body's runtime state |

Preset skills, such as a dance or a backflip, ship with a robot body. The skill library holds the rest, such as picking, pouring, and folding. Soma launches deployed skills, Pilot discovers them through Atlas, and Executor invokes them.

Every contract lives in [`capabilities/`](capabilities/), whether a service or a package implements it. Primitives and skills live in their own repositories. Currently, all 12 components are under the `system` directory for historical reasons.

## Documentation

Full documentation lives at **[book.robonix.ai](https://book.robonix.ai/)**.

**Getting started**

- [Quickstart](https://book.robonix.ai/getting-started/quickstart) — the full version of the Webots walkthrough in this README
- [AI Coding IDE & Agent Toolchain](https://book.robonix.ai/getting-started/ai-agent-ide) — develop & debug real robots or sims from DSH, Codex, Claude Code, Antigravity, Qoder, and Trae
- [Host Platforms](#host-platforms) — what is tested, and what is not

**Understanding the system**

- [Architecture overview](https://book.robonix.ai/architecture/components) — the control plane, and one full request end to end
- [Namespaces & contracts](https://book.robonix.ai/architecture/namespace-and-contracts) — how `robonix/primitive/*`, `robonix/service/*`, `robonix/skill/*`, and `robonix/system/*` relate
- [Interface catalog](https://book.robonix.ai/interface-catalog/) — every primitive and service contract, generated from `capabilities/`

**Building on it**

- [Package integration guide](https://book.robonix.ai/integration-guide/package-catalog) — write a package and publish it to the catalog
- [Package catalog](https://packages.robonix.ai/packages/) — every published package, browsable by kind
- [Robot catalog](https://packages.robonix.ai/robots/) — every published deployment, with its full dependency tree

## Changelog

Release history lives in [CHANGELOG.md](CHANGELOG.md), formatted per [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Contributors add entries under `## [Unreleased]`; they are moved into a versioned section at release time.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for the repository's license headers, code style, validation commands, commit format, human-authorship policy, and AI assistance disclosure rules.

## License

Mulan Permissive Software License, Version 2 (MulanPSL-2.0). See [LICENSE](LICENSE).
