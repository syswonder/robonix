---
name: Bug Report
about: Report a bug in Robonix
title: '[BUG] '
labels: 'type:bug'
assignees: ''

---

## Bug description
A clear, one-paragraph description of what's wrong.

## Affected component
Tick the closest match — maintainers confirm the final `comp:*` label.

**System** (`system/*`)
- [ ] atlas (capability registry)
- [ ] executor
- [ ] pilot (planner / VLM)
- [ ] liaison (voice / user I/O)
- [ ] scene (semantic + spatial map)
- [ ] sentinel / soma / scribe / chronos / keystone / vitals / nexus / llm-catalog / llm-metrics

**Services** (`services/*`)
- [ ] mapping / mapping_outdoor
- [ ] navigation / navigation_outdoor
- [ ] localization_outdoor
- [ ] arm_manipulation / grasp_planning
- [ ] speech (ASR / TTS) / voiceprint
- [ ] memory / memsearch
- [ ] verifier / client_gateway

**Primitives** (`primitives/*`)
- [ ] arm / audio / camera / chassis / description / gnss / gripper / hand / health / imu / lidar: `__________`

**Skills & Robot Deployments** (`skills/*`, `robots/*`)
- [ ] skill: `__________` (e.g. explore, pick)
- [ ] robot deployment: `robots/<brand>-<model>/` (manifest: `__________`)

**Tooling / cross-cutting**
- [ ] rbnx (CLI) / codegen / robonix-api (pylib) / capabilities & contracts / simulator / docs / ci
- [ ] Other / not sure

## Steps to reproduce
1. 
2. 
3. 

## Expected behavior
What should happen instead.

## Actual behavior
What actually happens. Include `rbnx caps` output if a provider is in ERROR.

## Environment
- OS / kernel: [e.g. Ubuntu 22.04, Linux 6.8 Jetson Thor]
- rbnx version: [`rbnx --version`]
- ROS 2 distro: [e.g. Humble] — only if a ROS-backed component is involved
- Deployment: [ ] webots sim  [ ] mujoco sim  [ ] real robot — manifest: [e.g. `robots/agilex-ranger-piper/deploy/no-arm/robonix_manifest.yaml`]
- Terminal (for `rbnx chat` / TUI issues): [e.g. VSCode integrated / gnome-terminal / TTY]
- Hardware: [robot base, camera, mic, …]

## Logs
```
# relevant lines from rbnx-boot/logs/<component>.log, or `docker logs <container>`
```

## Additional context
Anything else — screenshots, related issues / PRs, suspected cause.
