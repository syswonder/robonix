#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Both images carry the default Lite checkpoints. Application code is mounted at boot.
set -euo pipefail
cd "$(dirname "$0")/.."
export LC_ALL=C
sha256sum scripts/{image_tag,build}.sh scripts/prepare_{dualmap,docker}.py scripts/docker_profiles.json scene_service/inference_config.py \
    docker/{Dockerfile,Dockerfile.dualmap,.dockerignore,entrypoint.sh,no_shm_profile.xml,dualmap-inference.patch} \
    docker/requirements/*.txt | sha256sum | cut -d ' ' -f1
