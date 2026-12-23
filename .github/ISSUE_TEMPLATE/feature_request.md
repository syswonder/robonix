---
name: Feature Request
about: Suggest a new feature for Robonix
title: '[FEATURE] '
labels: 'type:feature'
assignees: ''

---

## Feature description
A clear, one-paragraph description of the proposed feature.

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

## Problem statement
What problem does this feature solve?

## Proposed solution
Describe your proposed solution.

## Alternatives considered
Any alternative approaches you've considered.

## Use case
A specific scenario where this feature would be useful.

## Additional context
Any other relevant information or mockups.
