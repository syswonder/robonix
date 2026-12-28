# Changelog

All notable changes to this project will be documented in this file. The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [1.2.0] - 2026-12-29

### Added

- **Deployments:** Run the Wheeltec R550 navigation stack with its chassis driver, the Dobot Nova2 arm, or the standalone Inspire RH56 hand. Use the MuJoCo deployments for Unitree Go2 and AgileX Ranger with Piper. [#450](https://github.com/syswonder/robonix/pull/450), [#525](https://github.com/syswonder/robonix/pull/525), [#456](https://github.com/syswonder/robonix/pull/456), [#418](https://github.com/syswonder/robonix/pull/418), [#523](https://github.com/syswonder/robonix/pull/523), [#455](https://github.com/syswonder/robonix/pull/455), [#457](https://github.com/syswonder/robonix/pull/457)
- **AUBO:** Select the iS7 model profile in the ARCS driver. [#524](https://github.com/syswonder/robonix/pull/524)
- **rbnx:** Keep instance names separate from package identity. `rbnx build` and `rbnx validate -f` fill missing `package_id` values from available package manifests and reject mismatches. Use `--no-fill-pkgid` to leave the deployment file unchanged. [5d3bbabb](https://github.com/syswonder/robonix/commit/5d3bbabbd47aa96bc3bb08526310bc94361705b8)
- **Robot deployments:** Deploy the AgileX Piper arm on RK3588. [#451](https://github.com/syswonder/robonix/pull/451)
- **Client:** Preview camera images in chat and RTDL details, expand thumbnails and inspect syntax-highlighted JSON. [Client changes](https://github.com/syswonder/robonix-client/compare/4f09a612...d851f3f)
- **Installation:** Install on Ubuntu or JetPack, diagnose host dependencies and model configuration with `rbnx doctor`, and download prebuilt container images with `rbnx pull-images`. [f1ceac26](https://github.com/syswonder/robonix/commit/f1ceac266e9de3862e3cdfd0bb5cd6176a62a71d)
- **Deployment:** Select a package subdirectory with `pkgpath` on a Git URL entry. Packages on the same URL and branch share a checkout. [#417](https://github.com/syswonder/robonix/pull/417)
- **Pilot and Client:** Switch between models configured in your LLM Catalog and adjust reasoning effort where supported. Inspect token usage, generation speed and response latency, and compact conversation history on demand. [#495](https://github.com/syswonder/robonix/pull/495), [robonix-client#29](https://github.com/syswonder/robonix-client/pull/29)
- **Keystone and Memory:** Manage accounts with `rbnx user`. Scope memory reads and writes to the user ID verified by Keystone. [d430677d](https://github.com/syswonder/robonix/commit/d430677d031321eb187e9d66d10a383ac1030bb9), [ff33be96](https://github.com/syswonder/robonix/commit/ff33be9602200fdd8ab5c2f333d0a30a3b45cda9)
- **Hardware integration:** Add shared drivers for RealSense and Orbbec cameras, Livox MID-360 lidar and IMU, the Wheeltec G70 GNSS receiver, and the LinkerHand O6 hand. [#421](https://github.com/syswonder/robonix/pull/421), [#425](https://github.com/syswonder/robonix/pull/425), [#427](https://github.com/syswonder/robonix/pull/427), [#448](https://github.com/syswonder/robonix/pull/448), [#462](https://github.com/syswonder/robonix/pull/462), [#476](https://github.com/syswonder/robonix/pull/476)
- **Pilot:** Forward the configured reasoning effort to models that support it. [#321](https://github.com/syswonder/robonix/pull/321)
- **RTDL:** Support `if` branches, `repeat` loops and bounded `while` loops in streamed plans. Bind verified step results to variables for use later in the same plan. [#288](https://github.com/syswonder/robonix/pull/288)
- **Executor:** Run Python steps in a persistent interpreter for each user and Pilot session. Reuse imports, variables and loaded models across plans in that session. [#378](https://github.com/syswonder/robonix/pull/378)
- **Skills:** Install a `SKILL.md` file and scripts as a skill without starting a service. [#378](https://github.com/syswonder/robonix/pull/378)
- **Atlas:** Reuse Channels for capability calls over MCP, gRPC and ROS 2 and track asynchronous executions. [#325](https://github.com/syswonder/robonix/pull/325), [#347](https://github.com/syswonder/robonix/pull/347), [#349](https://github.com/syswonder/robonix/pull/349), [#352](https://github.com/syswonder/robonix/pull/352), [#358](https://github.com/syswonder/robonix/pull/358)
- **Keystone and Sentinel:** Check session ownership and apply per-action rules using Keystone accounts and roles. Pilot and Executor accept anonymous requests by default. [#300](https://github.com/syswonder/robonix/pull/300)
- **Models:** Configure endpoints in a shared catalog and inspect call counts, token usage and latency with `rbnx llm-usage`. The shared Python client supports non-streaming calls to OpenAI Chat Completions, OpenAI Responses, Anthropic Messages and Gemini. [#297](https://github.com/syswonder/robonix/pull/297), [#320](https://github.com/syswonder/robonix/pull/320), [#379](https://github.com/syswonder/robonix/pull/379)
- **Chronos:** Estimate clock offsets from device observations and follow ROS simulation time through pauses and resets. [#307](https://github.com/syswonder/robonix/pull/307), [#340](https://github.com/syswonder/robonix/pull/340), [#341](https://github.com/syswonder/robonix/pull/341), [#371](https://github.com/syswonder/robonix/pull/371)
- **Scene:** Record and load outdoor maps, preview routes and navigate to named destinations using GNSS and IMU data. [#338](https://github.com/syswonder/robonix/pull/338), [#364](https://github.com/syswonder/robonix/pull/364)
- **Scene:** Run object detection and segmentation on the RK1828 NPU in AIBOX. [#324](https://github.com/syswonder/robonix/pull/324), [#351](https://github.com/syswonder/robonix/pull/351)
- **Client Gateway:** Stream camera images, maps and robot state to Robonix Client and accept motion commands. [#375](https://github.com/syswonder/robonix/pull/375), [#376](https://github.com/syswonder/robonix/pull/376), [#377](https://github.com/syswonder/robonix/pull/377)
- **Capability Contracts and Code Generation:** Add contracts for drone primitives, arm control, camera capture, gripper feedback and hand feedback. [#252](https://github.com/syswonder/robonix/pull/252), [#398](https://github.com/syswonder/robonix/pull/398)
- **Mapping:** Resume SLAM Toolbox mapping from a saved checkpoint or rebuild a selected area while preserving the rest of the map. [service-map-rbnx#40](https://github.com/syswonder/service-map-rbnx/pull/40), [#42](https://github.com/syswonder/service-map-rbnx/pull/42)
- **Navigation:** Hand off from indoor navigation to vision-language navigation (VLN) to approach a target using an instruction and camera images. The target must be visible directly ahead and unobstructed at handoff.
- **Manipulation:** Add a shared `pick` skill and services for object detection, grasp planning and arm motion. [robonix-package-catalog#99](https://github.com/syswonder/robonix-package-catalog/pull/99)
- **Clients:** Connect Studio, Perception and Control to Client Gateway and let users start a new chat from the sidebar. [robonix-client#24](https://github.com/syswonder/robonix-client/pull/24), [#27](https://github.com/syswonder/robonix-client/pull/27)
- **Robot support:** Add deployments for Unitree Go2-W, JAKA Lumi, Dobot Nova2, the dual-arm Nova2 chemistry bench and BeingBeyond D1 EDU. [robonix-package-catalog#80](https://github.com/syswonder/robonix-package-catalog/pull/80), [#87](https://github.com/syswonder/robonix-package-catalog/pull/87), [#91](https://github.com/syswonder/robonix-package-catalog/pull/91), [#101](https://github.com/syswonder/robonix-package-catalog/pull/101), [#102](https://github.com/syswonder/robonix-package-catalog/pull/102)
- **Hardware integration:** Add primitives for the AUBO C3 arm and Inspire RH56 hand and separate the AUBO i5H and i10H packages. [robonix-package-catalog#98](https://github.com/syswonder/robonix-package-catalog/pull/98), [#100](https://github.com/syswonder/robonix-package-catalog/pull/100), [#105](https://github.com/syswonder/robonix-package-catalog/pull/105)

### Changed

- **Packages:** Move shared drivers, services, skills and deployment files into `primitives/`, `services/`, `skills/` and `robots/`. These include mapping, navigation, exploration, grasp planning, arm motion and the pick skill. [#422](https://github.com/syswonder/robonix/pull/422), [#423](https://github.com/syswonder/robonix/pull/423), [#428](https://github.com/syswonder/robonix/pull/428), [#441](https://github.com/syswonder/robonix/pull/441), [#442](https://github.com/syswonder/robonix/pull/442), [#446](https://github.com/syswonder/robonix/pull/446), [#452](https://github.com/syswonder/robonix/pull/452), [#453](https://github.com/syswonder/robonix/pull/453), [#454](https://github.com/syswonder/robonix/pull/454), [#481](https://github.com/syswonder/robonix/pull/481)
- **Robot deployments:** Bring the Ranger and Piper, Unitree Go2 and Go2-W, Piper and LinkerHand O6 MuJoCo, Lynx S10 and Lite3 configurations into the main repository. [#429](https://github.com/syswonder/robonix/pull/429), [#431](https://github.com/syswonder/robonix/pull/431), [#432](https://github.com/syswonder/robonix/pull/432), [#435](https://github.com/syswonder/robonix/pull/435), [#443](https://github.com/syswonder/robonix/pull/443), [#506](https://github.com/syswonder/robonix/pull/506)
- **Package identifiers:** Update references to renamed built-in packages from `com.robonix.*` to `robonix.*`. Change verifier paths from `services/verifiers/` to `services/verifier/`. The model catalog and metrics crates now live under `system/pilot/`. [ba0e1715](https://github.com/syswonder/robonix/commit/ba0e171537932d60f348b68a5015bca579b87820), [be0315df](https://github.com/syswonder/robonix/commit/be0315dfda0e408b5690ff509a90dccf2eeebcdd)
- **Sentinel:** Run policy checks in a separate service. For the local JSON implementation, declare `system.sentinel: {}` and set `system.executor.sentinel_provider_id` to `sentinel`. Executor skips checks when no provider ID is configured. [#395](https://github.com/syswonder/robonix/pull/395)
- **ELITE LS65:** Use `robonix/primitive/elite_ls65/*` for the seven legacy pick MCP calls. Standard ROS 2 arm interfaces are unchanged. [#491](https://github.com/syswonder/robonix/pull/491)
- **Client Gateway:** Listen on `0.0.0.0:7870` by default. Set `host: 127.0.0.1` to restrict access to the local machine. [e00f92f5](https://github.com/syswonder/robonix/commit/e00f92f52c555bc2b4297396e2846d64d4a69b36)
- **Testing:** Discover package manifests across platforms, including packages under `robots/`, and allow manual Webots end-to-end runs. [#475](https://github.com/syswonder/robonix/pull/475), [#499](https://github.com/syswonder/robonix/pull/499)
- **Scene:** Share the TensorRT inference path between DualMap and ConceptGraphs. In a single-image test on Jetson Orin NX, DualMap peak RSS fell from 2406.8 MiB with the original Torch implementation to 749.5 MiB with TensorRT, a 69% reduction. Torch remains the default. [#333](https://github.com/syswonder/robonix/pull/333)
- **Mapping:** Return unused memory to the system periodically and reduce the data stored per node with the RTAB-Map `lean` profile. Keep the default `full` profile for maps you plan to extend. In 60-minute mapping runs on Jetson Orin NX, mean process PSS over the last five minutes fell from 1,495.4 MiB before optimization to 654.8 MiB with `full` and 587.5 MiB with `lean` (60.7% below baseline). On Jetson Orin Nano, switching from `full` to `lean` reduced mean PSS from 587.9 to 451.6 MiB (23.2%) and map database size from 274.98 to 53.44 MB (80.6%). [service-map-rbnx#44](https://github.com/syswonder/service-map-rbnx/pull/44), [#45](https://github.com/syswonder/service-map-rbnx/pull/45), [#48](https://github.com/syswonder/service-map-rbnx/pull/48)
- **Soma:** Read gripper state from `robonix/primitive/gripper/state`. Remove `state.open_position_m` from `soma.yaml` when upgrading. [#345](https://github.com/syswonder/robonix/pull/345)
- **Capability Contracts and Code Generation:** Regenerate bindings for the updated GNSS status message and use `clock_msgs` for clock interfaces. [#364](https://github.com/syswonder/robonix/pull/364), [#394](https://github.com/syswonder/robonix/pull/394)

### Fixed

- **Webots:** Use odometry to stop TIAGo after a bounded move. [#520](https://github.com/syswonder/robonix/pull/520)
- **Ranger:** Load the outdoor Nav2 parameters from the service checkout even when launched from a separate deployment directory. [9e06d4bd](https://github.com/syswonder/robonix/commit/9e06d4bdc4fa8ea67df932813a5ba4a9d8e8970a)
- **Python SDK:** Release unused synchronous gRPC slots promptly when completion callbacks are delayed. [5e8fd899](https://github.com/syswonder/robonix/commit/5e8fd899478300d4e7276ec627197286fed8d708)
- **Client:** Keep the active conversation selection separate across independent browser tabs. [e66123f](https://github.com/syswonder/robonix-client/commit/e66123f)
- RTAB-Map now refreshes occupancy grids for laser-only 2D mapping by default while the robot is stationary. Explicit overrides are preserved. ([895c733e](https://github.com/syswonder/robonix/commit/895c733e))
- Piper MoveIt error strings and the Go2 `cv_bridge` header were updated for Jazzy build compatibility. Build scripts for JAKA body joints, Go2 chassis, and semantic navigation now select the active ROS distribution and fall back to Humble. ([c9493f43](https://github.com/syswonder/robonix/commit/c9493f43), [944a4953](https://github.com/syswonder/robonix/commit/944a4953))
- Go2W native speech now retries model downloads via the official GitHub public release URL after HTTP errors on the REST asset endpoint. Existing size and checksum checks are preserved. ([ced0f163](https://github.com/syswonder/robonix/commit/ced0f163))
- **Pilot:** Log rejected plans, parse RTDL inside Markdown fences and compact history when the model reports a context overflow. Keep runtime inspection available during an active turn. [#413](https://github.com/syswonder/robonix/pull/413), [#474](https://github.com/syswonder/robonix/pull/474), [#495](https://github.com/syswonder/robonix/pull/495), [a588007c](https://github.com/syswonder/robonix/commit/a588007c1be16c55258fcc97984578c5ac1c914a)
- **Python SDK:** Use spare RPC capacity for asynchronous status and cancellation calls, apply unary gRPC deadlines, raise `TimeoutError` on Atlas lookup timeouts, budget channel cleanup separately and reject duplicate MCP tool names. [#410](https://github.com/syswonder/robonix/pull/410), [#503](https://github.com/syswonder/robonix/pull/503), [#510](https://github.com/syswonder/robonix/pull/510), [#511](https://github.com/syswonder/robonix/pull/511), [#515](https://github.com/syswonder/robonix/pull/515)
- **SLAM Toolbox:** Reduce transform delays during grid rendering and preserve the live map for review after a mapping guard fault. Tune Webots TIAGo loop closure without changing shared defaults. [#517](https://github.com/syswonder/robonix/pull/517), [#518](https://github.com/syswonder/robonix/pull/518)
- **Robot deployments:** Set the initial Nav2 speed for Ranger without an arm. Refresh the Go2 indoor robot description and mapping patches and check all four patches offline. [#514](https://github.com/syswonder/robonix/pull/514), [#519](https://github.com/syswonder/robonix/pull/519)
- **Client Gateway:** Allow slow map operations to finish. [#512](https://github.com/syswonder/robonix/pull/512)
- **Scene:** Isolate native build dependencies on Jetson. [#513](https://github.com/syswonder/robonix/pull/513)
- **Client:** Report incomplete replies and distinguish Pilot dispatch failures from active turn conflicts. [robonix-client#26](https://github.com/syswonder/robonix-client/pull/26), [robonix-client#28](https://github.com/syswonder/robonix-client/pull/28)
- **Exploration:** Accept navigation speed-limit endpoints in ExploreController. [48412bdb](https://github.com/syswonder/robonix/commit/48412bdbfe373a7d33d5a56f79c11de53dc74351)
- **Pilot:** Retry transient model failures with backoff and report the cause and wait time. Stop automatic retries once an action has been dispatched to avoid running it twice. Preserve task error codes through Liaison. [#403](https://github.com/syswonder/robonix/pull/403), [#397](https://github.com/syswonder/robonix/pull/397)
- **Pilot:** Send images with their actual media type and handle provider-specific prompt caching options. [#332](https://github.com/syswonder/robonix/pull/332), [#387](https://github.com/syswonder/robonix/pull/387)
- **Executor:** Keep long step outputs available for retrieval. Accept plans only when Executor is active. [#319](https://github.com/syswonder/robonix/pull/319), [#322](https://github.com/syswonder/robonix/pull/322)
- **Soma:** Stop packages started during a failed boot and calculate observation age against the selected time reference. [#404](https://github.com/syswonder/robonix/pull/404), [#372](https://github.com/syswonder/robonix/pull/372)
- **Python SDK:** Keep control calls responsive during busy streams and allow larger gRPC messages on both clients and providers. [#361](https://github.com/syswonder/robonix/pull/361), [#363](https://github.com/syswonder/robonix/pull/363), [#366](https://github.com/syswonder/robonix/pull/366), [#401](https://github.com/syswonder/robonix/pull/401)
- **Atlas:** Measure heartbeat timeouts with a monotonic clock so system clock changes do not mark components offline. [#328](https://github.com/syswonder/robonix/pull/328)
- **Capability Contracts and Code Generation:** Reject duplicate protobuf service names. [#389](https://github.com/syswonder/robonix/pull/389)
- **Mapping:** Keep the full map available for localization after loading it and publish point clouds on the registered Atlas topic. [service-map-rbnx#46](https://github.com/syswonder/service-map-rbnx/pull/46), [#52](https://github.com/syswonder/service-map-rbnx/pull/52)
- **Navigation:** Stop the robot when depth input stalls and turn toward the path when its first segment starts behind the robot. [service-navigation-rbnx#23](https://github.com/syswonder/service-navigation-rbnx/pull/23), [#26](https://github.com/syswonder/service-navigation-rbnx/pull/26)

### Removed

- **Memory:** Remove the deprecated `services/memsearch/` package. [be0315df](https://github.com/syswonder/robonix/commit/be0315dfda0e408b5690ff509a90dccf2eeebcdd)
- **Client:** Remove the legacy `/api/perception/*` routes. Perception and Control now require Client Gateway. [robonix-client#24](https://github.com/syswonder/robonix-client/pull/24)
- **Liaison:** Remove `--pilot-endpoint`, `ROBONIX_PILOT_ENDPOINT` and `system.liaison.pilot_endpoint`. Liaison now discovers Pilot through Atlas. [#347](https://github.com/syswonder/robonix/pull/347)

## [1.1.0] - 2026-11-05

### Added

- **Pilot:** Add multi-task management, per-task execution tracking and session recovery. [#250](https://github.com/syswonder/robonix/pull/250), [#281](https://github.com/syswonder/robonix/pull/281)
- **Pilot:** Support constrained RTDL generation on model backends that accept JSON Schema. [#250](https://github.com/syswonder/robonix/pull/250), [#272](https://github.com/syswonder/robonix/pull/272)
- **Executor:** Dispatch executable RTDL steps while the model is still generating the plan. [#280](https://github.com/syswonder/robonix/pull/280)
- **Executor:** Verify action effects with before-and-after camera images and scene pose checks; allow verification to overlap subsequent execution. [#242](https://github.com/syswonder/robonix/pull/242), [#251](https://github.com/syswonder/robonix/pull/251), [#294](https://github.com/syswonder/robonix/pull/294)
- **Scene:** Add DualMap as an experimental perception backend, a bilingual Rerun semantic-map viewer and object-correction interfaces. [#234](https://github.com/syswonder/robonix/pull/234), [#243](https://github.com/syswonder/robonix/pull/243), [#248](https://github.com/syswonder/robonix/pull/248)
- **Chronos:** Add Rust and Python time interfaces, caller-supplied simulation time, clock-quality checks, and stale-time and backward-time detection. [#283](https://github.com/syswonder/robonix/pull/283), [#298](https://github.com/syswonder/robonix/pull/298)
- **CLI (rbnx):** Support disabled manifest entries while preserving their configuration; Atlas, Executor and Soma remain required. Record deployed package commits. [#247](https://github.com/syswonder/robonix/pull/247)
- **Config specs:** Add strict configuration schemas for validation and configuration forms, while retaining free-text specs. [#264](https://github.com/syswonder/robonix/pull/264)
- **Capability Contracts and Code Generation:** Declare capability transports and add `llm_callable` metadata to control which contracts the planner sees. [#242](https://github.com/syswonder/robonix/pull/242), [#296](https://github.com/syswonder/robonix/pull/296)
- **Testing:** Add 42 Pilot model-benchmark cases across 7 capability dimensions and a [Hub model leaderboard](https://hub.robonix.ai/discover/models). [#282](https://github.com/syswonder/robonix/pull/282), [#299](https://github.com/syswonder/robonix/pull/299)
- **Mapping:** Add slam_toolbox 2D laser mapping and global localization with visual confirmation of candidate poses. [service-map-rbnx#24](https://github.com/syswonder/service-map-rbnx/pull/24), [#31](https://github.com/syswonder/service-map-rbnx/pull/31), [#35](https://github.com/syswonder/service-map-rbnx/pull/35), [#36](https://github.com/syswonder/service-map-rbnx/pull/36), [#37](https://github.com/syswonder/service-map-rbnx/pull/37)
- **Navigation:** Integrate depth-camera obstacle observations with lidar and expose the global costmap through Atlas. [service-navigation-rbnx#19](https://github.com/syswonder/service-navigation-rbnx/pull/19), [#21](https://github.com/syswonder/service-navigation-rbnx/pull/21), [#267](https://github.com/syswonder/robonix/pull/267), [#275](https://github.com/syswonder/robonix/pull/275)
- **Ecosystem:** Launch [Robonix Hub](https://hub.robonix.ai) for community packages and robot configurations, and Robonix Console for one-command installation and web-based deployment configuration, service control, logs, configuration history, rollback, backup and sharing. See the [Hub and Console guide](https://book.robonix.ai/getting-started/hub-console). [#305](https://github.com/syswonder/robonix/pull/305), [robonix-book#29](https://github.com/syswonder/robonix-book/pull/29)
- **Clients:** Add layered perception views, an RTDL execution tree, per-task plans and calls, service pages, bilingual interfaces and robot-health displays. Add [Robonix Client for Android](https://github.com/syswonder/robonix-client-android) with voice task submission, perception views, RTDL execution, robot health and a 3D robot model. [robonix-client#12](https://github.com/syswonder/robonix-client/pull/12), [#13](https://github.com/syswonder/robonix-client/pull/13), [#14](https://github.com/syswonder/robonix-client/pull/14), [#15](https://github.com/syswonder/robonix-client/pull/15), [#16](https://github.com/syswonder/robonix-client/pull/16)
- **Robot support:** Add MirrorMe BPX, JAKA Mini with TG-9801 or LinkerHand O6, AUBO i5H, and AgileX Piper on RK3588 with NPU-based object detection. [robonix-package-catalog#46](https://github.com/syswonder/robonix-package-catalog/pull/46), [#52](https://github.com/syswonder/robonix-package-catalog/pull/52), [#54](https://github.com/syswonder/robonix-package-catalog/pull/54), [#69](https://github.com/syswonder/robonix-package-catalog/pull/69), [#74](https://github.com/syswonder/robonix-package-catalog/pull/74)
- **Simulation (MuJoCo):** Add Unitree Go2, AgileX Ranger with Piper, and Piper with LinkerHand O6 deployments. [robonix-package-catalog#45](https://github.com/syswonder/robonix-package-catalog/pull/45), [#47](https://github.com/syswonder/robonix-package-catalog/pull/47), [#60](https://github.com/syswonder/robonix-package-catalog/pull/60)
- **Hardware integration:** Extend LinkerHand O6 and Orbbec camera integration, add camera and lidar primitives for Lynx S10, and add seven sport-action skills for Unitree Go2. [#289](https://github.com/syswonder/robonix/pull/289), [robonix-package-catalog#53](https://github.com/syswonder/robonix-package-catalog/pull/53), [#56](https://github.com/syswonder/robonix-package-catalog/pull/56), [#68](https://github.com/syswonder/robonix-package-catalog/pull/68)
- **Deployment:** Support Jetson Orin Nano and Orin NX deployments, RK3588 for AgileX Piper, and x86_64 Linux development and simulation.

### Changed

- **Pilot:** Use a cache-stable prompt layout and bounded history compaction to reduce model API overhead. [#250](https://github.com/syswonder/robonix/pull/250)
- **Scene:** Add optional TensorRT inference for ConceptGraphs, ONNX Runtime text encoders and shared NumPy fusion while retaining Torch as the default. Single-image inference peak process memory decreases from approximately 2.8 GB to 0.7 GB, about 74%. [#312](https://github.com/syswonder/robonix/pull/312)
- **Speech and Audio:** Use int8 Paraformer streaming ASR and CAM++ voiceprint recognition. Peak ASR memory decreases from 3981 MB to 396 MB, about 90%; peak voiceprint memory decreases from 666 MB to 127 MB, about 81%. Upgrade Speech and Liaison together. [#312](https://github.com/syswonder/robonix/pull/312)
- **Mapping:** Improve single-scan Top-1 localization success on Intel Lab, Freiburg 079 and MIT CSAIL from 73.6%, 70.2% and 64.6% to 96.2%, 97.4% and 89.0%, respectively. [service-map-rbnx#31](https://github.com/syswonder/service-map-rbnx/pull/31), [#35](https://github.com/syswonder/service-map-rbnx/pull/35), [#36](https://github.com/syswonder/service-map-rbnx/pull/36), [#37](https://github.com/syswonder/service-map-rbnx/pull/37)
- **Exploration:** Integrate MRTSP planning and map optimization. [skill-explore-rbnx#9](https://github.com/syswonder/skill-explore-rbnx/pull/9)
- **Point-cloud-to-laser-scan service:** Optimize the conversion pipeline.

### Fixed

- **Pilot:** Recover from failed leaves during streamed generation without redispatching completed work, retain failure feedback, and retry a failed model-stream connection once. [#302](https://github.com/syswonder/robonix/pull/302)
- **Runtime:** Report provider exits promptly, clean up failed starts and interrupted boot, and preserve cancellation and terminal-state handling. [#228](https://github.com/syswonder/robonix/pull/228)
- **Scene:** Preserve the active map binding, annotations and photos when saving another named map, retain map geometry across corrected-pose gaps, and restore semantic objects after restart. [7fb25b7d](https://github.com/syswonder/robonix/commit/7fb25b7d865b6753544b1daffdcafe46bdc9b533)
- **Scene:** Align TensorRT YOLO NMS with Torch best-class selection, correct frame handling, retain DualMap tracks for the intended keyframe window, and recover Rerun views after restart. [#312](https://github.com/syswonder/robonix/pull/312), [55d0baa3](https://github.com/syswonder/robonix/commit/55d0baa32a0efc46c5adcdc3f43b63bf606e41ea)
- **Scene and Memory:** Reuse inference for unchanged frames, handle malformed upstream messages, and improve state recovery and concurrent access. [#231](https://github.com/syswonder/robonix/pull/231), [#245](https://github.com/syswonder/robonix/pull/245)
- **Navigation:** Improve velocity control and spin timeouts; retain nearby obstacles during Webots costmap recovery. [service-navigation-rbnx#15](https://github.com/syswonder/service-navigation-rbnx/pull/15), [#16](https://github.com/syswonder/service-navigation-rbnx/pull/16), [e2a13183](https://github.com/syswonder/robonix/commit/e2a13183952c6fa6172fd71b3fc1e234d02b28a2)
- **Speech and Audio:** Improve long-text Tencent TTS playback and Edge TTS compatibility. [#230](https://github.com/syswonder/robonix/pull/230), [#291](https://github.com/syswonder/robonix/pull/291)
- **Packages:** Isolate subscription callbacks. [#293](https://github.com/syswonder/robonix/pull/293)
- **Simulation (Webots):** Improve viewer asset loading and depth-frame registration; pin tf2 to 0.25.24. [#240](https://github.com/syswonder/robonix/pull/240), [#256](https://github.com/syswonder/robonix/pull/256), [#270](https://github.com/syswonder/robonix/pull/270)
- **Build:** Support LoongArch64 builds with a system `protoc`. [#249](https://github.com/syswonder/robonix/pull/249)

### Removed

- **Voiceprint:** Remove the ECAPA-TDNN backend in favor of CAM++. Re-enroll existing speakers for the new embedding model; enrollment files are preserved during loading. [#312](https://github.com/syswonder/robonix/pull/312)

## [1.1.0-beta.1] - 2026-10-01

Pre-release for the invite-only beta of [Robonix Hub](https://hub.robonix.ai), the web console that installs, configures and runs Robonix deployments on a robot. Hub installs this version. From this release on, every Rust crate and Python package carries the release version; Python spells it `1.1.0b1`.

### Added

- **Scene:** Add DualMap as a selectable perception backend, and use it by default where the image carries it (experimental). [#243](https://github.com/syswonder/robonix/pull/243)
- **Scene:** Select a perception profile (lite, full, annotate) from the manifest. [#243](https://github.com/syswonder/robonix/pull/243)
- **Scene:** Add object-correction contracts, also as MCP tools, and evict objects that are visibly gone from the upstream ConceptGraphs map. [#234](https://github.com/syswonder/robonix/pull/234)
- **Scene:** Draw the semantic map with rerun, in a web UI that shows the map rather than the registry. [#248](https://github.com/syswonder/robonix/pull/248)
- **Scene:** Add room-aware semantic goals. [#228](https://github.com/syswonder/robonix/pull/228)
- **Executor:** Add a result-verification framework, a VLM result verifier, and a scene verifier that checks the reached position and yaw. [#242](https://github.com/syswonder/robonix/pull/242)
- **Executor:** Add a VERIFYING state and overlapping verification rules. [#251](https://github.com/syswonder/robonix/pull/251)
- **Capability Contracts and Code Generation:** Add `llm_callable` metadata to control which contracts the planner sees. [#242](https://github.com/syswonder/robonix/pull/242)
- **Pilot:** Archive each session to a transcript and restore it after a restart. [#250](https://github.com/syswonder/robonix/pull/250)
- **Pilot:** Resolve namespaced provider model profiles and require verified model context budgets. [#250](https://github.com/syswonder/robonix/pull/250)
- **Pilot:** Keep the stream alive while a reasoning model thinks. [#250](https://github.com/syswonder/robonix/pull/250)
- **Liaison:** Let a client end voice capture and submit early. [#232](https://github.com/syswonder/robonix/pull/232)
- **Liaison:** Stream hands-free voice events to clients. [#228](https://github.com/syswonder/robonix/pull/228)
- **CLI (rbnx):** Record which package commits a deployment actually ran. [#247](https://github.com/syswonder/robonix/pull/247)
- **CLI (rbnx):** Give components a session directory and keep it on `rbnx clean`. [#250](https://github.com/syswonder/robonix/pull/250)
- **Simulation (Webots):** Register the client audio bridge beside ALSA audio. [#228](https://github.com/syswonder/robonix/pull/228)
- **Simulation (Webots):** Publish the simulator's own robot pose as an evaluation reference. [#243](https://github.com/syswonder/robonix/pull/243)

### Changed

- **Runtime:** Standardize provider lifecycle management; every provider needs a lifecycle driver. [#228](https://github.com/syswonder/robonix/pull/228)
- **Pilot:** Keep per-task context in history bounded by tokens, with a cache-stable prompt layout and bounded history compaction. [#250](https://github.com/syswonder/robonix/pull/250)
- **Pilot:** Describe the RTDL envelope to the provider as a JSON schema. [#250](https://github.com/syswonder/robonix/pull/250)
- **Workspace:** Version the Rust crates and Python packages with the release. Through 1.0.0 the crates read 0.1.0 and the Python packages 0.0.0 to 0.1.0rc1.

### Fixed

- **Runtime:** Report provider exits immediately, reap failed providers, and harden boot cleanup and task cancellation. [#228](https://github.com/syswonder/robonix/pull/228)
- **Scene:** Reuse unchanged VLM inference. [#231](https://github.com/syswonder/robonix/pull/231)
- **Scene:** Survive malformed upstream messages and keep the unauthenticated web UI on loopback by default. [#245](https://github.com/syswonder/robonix/pull/245)
- **Scene:** Place and photograph each object from the frame it was seen in. [1f437909](https://github.com/syswonder/robonix/commit/1f437909995c5f2aef468f9b634982254b7b6115)
- **Speech and Audio:** Split long Tencent TTS input. [#230](https://github.com/syswonder/robonix/pull/230)
- **Scribe:** Build on non-Unix targets. [#236](https://github.com/syswonder/robonix/pull/236)
- **Build:** Build on LoongArch64 by honoring a system `protoc`. [#249](https://github.com/syswonder/robonix/pull/249)
- **Simulation (Webots):** Load remote viewer assets through the proxy. [#256](https://github.com/syswonder/robonix/pull/256)
- **Simulation (Webots):** Give the registered depth image the optical frame it is registered to. [#240](https://github.com/syswonder/robonix/pull/240)
- **Testing:** Wait for a usable map before the post-restart scenario pass. [#244](https://github.com/syswonder/robonix/pull/244)
- **Quickstart:** Let a freshly installed machine run the quickstart. [#248](https://github.com/syswonder/robonix/pull/248)

## [1.0.0] - 2026-08-15

First stable release of Robonix, an operating system for embodied artificial intelligence.

### Added

- **Capability Contracts and Code Generation:** Add package manifests specification. [#27](https://github.com/syswonder/robonix/pull/27)
- **Capability Contracts and Code Generation:** Add capability contracts for primitives, services, and system components. [#27](https://github.com/syswonder/robonix/pull/27)
- **Capability Contracts and Code Generation:** Add contract and ROS IDL code generation for Python and Rust (`rbnx codegen`). [0c4da9b2](https://github.com/syswonder/robonix/commit/0c4da9b21d8aee9698ce0536b0fe92e88b88742a)
- **Capability Contracts and Code Generation:** Add a canonical ROS 2 interface overlay for generated code. [#58](https://github.com/syswonder/robonix/pull/58)
- **Capability Contracts and Code Generation:** Add a contract and ROS IDL reference generator. [#60](https://github.com/syswonder/robonix/pull/60)
- **Capability Contracts and Code Generation:** Add arm primitive contracts. [#142](https://github.com/syswonder/robonix/pull/142)
- **Capability Contracts and Code Generation:** Add dexterous-hand primitive contracts. [#119](https://github.com/syswonder/robonix/pull/119)
- **Capability Contracts and Code Generation:** Add quadruped primitive contracts. [#154](https://github.com/syswonder/robonix/pull/154)
- **Python API (robonix-api):** Publish the robonix-api Python library for building capability providers on PyPI. [#43](https://github.com/syswonder/robonix/pull/43)
- **Atlas:** Add capability registration. [#27](https://github.com/syswonder/robonix/pull/27)
- **Atlas:** Add capability discovery. [#27](https://github.com/syswonder/robonix/pull/27)
- **Atlas:** Add capability lifecycle management. [#31](https://github.com/syswonder/robonix/pull/31)
- **Atlas:** Add package deployment integration. [#27](https://github.com/syswonder/robonix/pull/27)
- **Atlas:** Allow advisory provider namespaces for heterogeneous deployments. [#141](https://github.com/syswonder/robonix/pull/141)
- **Pilot:** Add RTDL planning. [#37](https://github.com/syswonder/robonix/pull/37)
- **Pilot:** Add RTDL forest execution. [#92](https://github.com/syswonder/robonix/pull/92)
- **Pilot:** Add live task graphs. [#92](https://github.com/syswonder/robonix/pull/92)
- **Pilot:** Add mid-task steering. [#92](https://github.com/syswonder/robonix/pull/92)
- **Executor:** Add parallel operation support. [#38](https://github.com/syswonder/robonix/pull/38)
- **Executor:** Add targeted RTDL plan cancellation. [#110](https://github.com/syswonder/robonix/pull/110)
- **Navigation:** Add dynamic speed-limit contracts. [#187](https://github.com/syswonder/robonix/pull/187)
- **Soma:** Add the Soma robot self-description subsystem. [#109](https://github.com/syswonder/robonix/pull/109)
- **Soma:** Share the manifest lifecycle and publish the robot footprint. [771b457d](https://github.com/syswonder/robonix/commit/771b457dc68cc3822f4f7910845a84d1cb5c324e)
- **Vitals:** Add robot health-stream ingestion. [#111](https://github.com/syswonder/robonix/pull/111)
- **Vitals:** Add component-tree normalization. [#111](https://github.com/syswonder/robonix/pull/111)
- **Vitals:** Add health monitoring. [#219](https://github.com/syswonder/robonix/pull/219)
- **Scene:** Add scene-graph relation inference. [#39](https://github.com/syswonder/robonix/pull/39)
- **Scene:** Add stable object persistence across restarts. [#78](https://github.com/syswonder/robonix/pull/78)
- **Scene:** Add hardware-aware perception. [#89](https://github.com/syswonder/robonix/pull/89)
- **Scene:** Add VLM-primary scene graphs. [#116](https://github.com/syswonder/robonix/pull/116)
- **Scene:** Add map-scoped persistent state. [#129](https://github.com/syswonder/robonix/pull/129)
- **Scene:** Add room and object save/restore. [#137](https://github.com/syswonder/robonix/pull/137)
- **Scene:** Add save-token-scoped semantic-map persistence. [#172](https://github.com/syswonder/robonix/pull/172)
- **Scene:** Add stable room-region queries. [#179](https://github.com/syswonder/robonix/pull/179)
- **Scene:** Expose the robot yaw through `list_objects`. [0b2ba7a2](https://github.com/syswonder/robonix/commit/0b2ba7a2998725d24a7af5b7bf997d844be5647a)
- **Liaison:** Add voiceprint identification. [#47](https://github.com/syswonder/robonix/pull/47)
- **Liaison:** Add remote voice access. [#115](https://github.com/syswonder/robonix/pull/115)
- **Liaison:** Add hands-free interaction. [#139](https://github.com/syswonder/robonix/pull/139)
- **Liaison:** Add task interruption. [#139](https://github.com/syswonder/robonix/pull/139)
- **Speech and Audio:** Add `speak`/`list_speakers` MCP tools. [ee45aa6a](https://github.com/syswonder/robonix/commit/ee45aa6a19edd2ce0b1d326e696e1bd2c27881f2)
- **Memory:** Add the memgraph structured memory service: a causal knowledge-graph (CKG) with tag-indexed, vector-searchable nodes, scene-watch memory building, and `remember`/`hybrid_search`/`promote` contracts. [#171](https://github.com/syswonder/robonix/pull/171)
- **Memory:** Add the memsearch vector-search memory backend. [#22](https://github.com/syswonder/robonix/pull/22)
- **Memory:** Auto-detect the ONNX/Ollama embedding backend. [0845dc75](https://github.com/syswonder/robonix/commit/0845dc751336902ff86b2ad42c1cab78e7701870)
- **Scribe:** Add structured system journaling. [#93](https://github.com/syswonder/robonix/pull/93)
- **Deployment:** Add ARM64 deployment support. [#106](https://github.com/syswonder/robonix/pull/106)
- **Deployment:** Add Jetson deployment support. [#106](https://github.com/syswonder/robonix/pull/106)
- **Deployment:** Add Webots simulation scenarios. [#132](https://github.com/syswonder/robonix/pull/132)
- **Deployment:** Add GPU-optimized browser streaming. [#144](https://github.com/syswonder/robonix/pull/144)
- **Deployment:** Add self-contained deployments. [#146](https://github.com/syswonder/robonix/pull/146)
- **CLI (rbnx):** Add `rbnx init` and `rbnx package-new` commands. [#29](https://github.com/syswonder/robonix/pull/29)
- **CLI (rbnx):** Add `rbnx update` with remote-provider freshness checks. [7b54a1fc](https://github.com/syswonder/robonix/commit/7b54a1fcad4fe41d732fd0d12a90680bf2bc6adf)
- **CLI (rbnx):** Select package manifests per deployment target. [f15e2e42](https://github.com/syswonder/robonix/commit/f15e2e42c5b5ca6e653fe169708b07d3f1cbe559)
- **CLI (rbnx):** Scaffold robot deployment manifests. [18d1e78d](https://github.com/syswonder/robonix/commit/18d1e78d7a83ef1bde2170a3995c037fda2ca0e4)
- **CLI (rbnx):** Support offline deployment builds. [#163](https://github.com/syswonder/robonix/pull/163)
- **Simulation (Webots):** Add speech and voiceprint to the base simulation deployment. [a6541c2b](https://github.com/syswonder/robonix/commit/a6541c2bca85da2e8576e63077b8f4b63f61971e)
- **Packages:** Document published robot deployments. [#192](https://github.com/syswonder/robonix/pull/192)
- **Packages:** Document the Webots TIAGo deployment. [efec93b9](https://github.com/syswonder/robonix/commit/efec93b93d76f98e04e63e4b456c60c1bdc0781e)
- **Packages:** Document the package catalog API and contribution flow. [91f1051d](https://github.com/syswonder/robonix/commit/91f1051d7fa621820253fcb3958473a0955449a7), [1e4e4fa1](https://github.com/syswonder/robonix/commit/1e4e4fa177d47467839476fbdf4c86e617f63b3d)

### Changed

- **Atlas:** Adopt the capability-provider contract model (`provider_id`/`provider_kind`, CapabilityProvider/Capability). [27e83d40](https://github.com/syswonder/robonix/commit/27e83d40ad9e616942ae0e482176a630bdc9a41a), [aa57440e](https://github.com/syswonder/robonix/commit/aa57440ee807297255909c3f88cd787aede05cf9)
- **Pilot:** Make planning state-aware. [#174](https://github.com/syswonder/robonix/pull/174)
- **Pilot:** Reduce repeated static planning context. [#210](https://github.com/syswonder/robonix/pull/210)
- **Navigation:** Drive simulated navigation with nav2 and expose an rviz goal relay. [2515f259](https://github.com/syswonder/robonix/commit/2515f259b83942853a076e270ed39b419b4bd38e), [6aff678d](https://github.com/syswonder/robonix/commit/6aff678d0068199f12b676864f1e77f4559e0d03)
- **Scene:** Make the ROS distribution a build-time choice. [403b0ed9](https://github.com/syswonder/robonix/commit/403b0ed9593393588c08321386da41d95b2fe3c0)
- **Scene:** Speed up goal-room queries by stopping at the nearest safe cell. [e180e60e](https://github.com/syswonder/robonix/commit/e180e60e69e13d5282788ae49547bc85b724e239)

### Fixed

- **Atlas:** Mint valid ROS 2 collision endpoints. [5b4ed3d3](https://github.com/syswonder/robonix/commit/5b4ed3d31e128ffc4368d9aa1df351bf1d1218ef)
- **Pilot:** Improve RTDL control reliability. [#174](https://github.com/syswonder/robonix/pull/174)
- **Pilot:** Retain dispatched RTDL plans across replans. [583d1e0b](https://github.com/syswonder/robonix/commit/583d1e0bc37f3bd5d65c892479d8e1f59241f340)
- **Pilot:** Keep the URDF out of the system prompt. [af7f2281](https://github.com/syswonder/robonix/commit/af7f22812ffab8dd6e621ffc5760389b78242081)
- **Navigation:** Configure the simulated navigation speed policy. [7d0ae28c](https://github.com/syswonder/robonix/commit/7d0ae28c6028fc90af8ddfe746ce41fb5ef54e8b)
- **Scene:** Retain reliable occupancy maps for late subscribers. [f9e16ea9](https://github.com/syswonder/robonix/commit/f9e16ea9e8c566ff51bab3a9be314a05137f3b71)
- **Speech and Audio:** Refresh the Tencent ASR runtime configuration and bypass the ambient proxy. [669d4390](https://github.com/syswonder/robonix/commit/669d4390406e5ae0d1fdeb9eb70ebe2d7499c529), [d0eae744](https://github.com/syswonder/robonix/commit/d0eae74462fad8e5f6042613b5f5e9133ac0bff1)
- **Speech and Audio:** Suppress duplicated revised ASR transcripts. [94001d38](https://github.com/syswonder/robonix/commit/94001d384e94abb4da7261cc073c9e8a198acf35)
- **Speech and Audio:** Load prewarmed voiceprint checkpoints locally (ModelScope; JetPack Torch on aarch64). [6312a4d2](https://github.com/syswonder/robonix/commit/6312a4d29118a096b38d9b98619d50ea0c471144), [eb93edb9](https://github.com/syswonder/robonix/commit/eb93edb912ca0795af954607c8d6c868cda03c34), [5ba9e6e6](https://github.com/syswonder/robonix/commit/5ba9e6e6a657906a8bc1a26dbab94079247e96a7)
- **Speech and Audio:** Bind the default speaker and preserve the deploy environment on shutdown. [895f8152](https://github.com/syswonder/robonix/commit/895f8152b91211578798d2641ff59efc5747c777)
- **Speech and Audio:** Route the macOS audio bridge over a direct WebSocket. [3fe683e1](https://github.com/syswonder/robonix/commit/3fe683e1dba1ccc808dd8f19fe885d7f52ab6fa1)
- **Memory:** Surface memsearch startup logging and warm the embedding model at build time. [#114](https://github.com/syswonder/robonix/pull/114)
- **Memory:** Configure ONNX Runtime safely on Jetson. [93bf9b5d](https://github.com/syswonder/robonix/commit/93bf9b5da762e94f9610662722ef87afc2c8a3ef)
- **Memory:** Do not crash the memory service on a stale Scene Hook port. [bbd990b6](https://github.com/syswonder/robonix/commit/bbd990b630759fa1c5768c7dfcf240f6a3c522e6)
- **CLI (rbnx):** Prebuild system packages before registration. [7b13889d](https://github.com/syswonder/robonix/commit/7b13889d9fa2dd31a4fcb470ee0e85a7b6ad6de9)
- **CLI (rbnx):** Preserve colcon overlays during codegen and apply the deploy environment consistently. [cf43e978](https://github.com/syswonder/robonix/commit/cf43e9783958df735bc77d28e8c2caf0d178c650), [fdf85218](https://github.com/syswonder/robonix/commit/fdf852183ecce0a7de0285c4e0ea424005d6d774)
- **Simulation (Webots):** Stabilize multimodal RTAB-Map mapping and preserve depth-only obstacles. [76771012](https://github.com/syswonder/robonix/commit/76771012e3412042f413440ae87ee3c5fcd10777), [a81438d5](https://github.com/syswonder/robonix/commit/a81438d59d6d3dae856da185d463e4ea49fe8dac), [c98e5314](https://github.com/syswonder/robonix/commit/c98e5314ae2d5c037b611ca44579d2748eadf388)
- **Testing:** Stop swallowing timeout failures behind a NameError. [fcd3da15](https://github.com/syswonder/robonix/commit/fcd3da1527563b465bde3199f8dfb815f023a576)
