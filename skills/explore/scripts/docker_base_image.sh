#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Shared Docker image helper for Robonix build & sim scripts.
#
# 1. robonix_ensure_local_base_image <local_tag> <upstream_image>
#    Creates a local base alias (e.g. robonix-ros:humble-ros-base) using
#    China-friendly Docker Hub mirrors first so BuildKit avoids repeated
#    remote metadata checks.
#
# 2. robonix_ensure_prebuilt_image <local_tag> <image_name> [tag]
#    Tries to pull a prebuilt Robonix image from GHCR via China-friendly
#    mirrors first (ghcr.m.daocloud.io, ghcr.nju.edu.cn, ghcr.io) and tags it
#    as <local_tag>, skipping a 10-20 minute local docker build.
#    Returns 0 when <local_tag> is ready (already cached or pulled), 1 when
#    the caller should fall back to local `docker build`.
#
# Controls:
#   ROBONIX_PREBUILT_IMAGES=auto|1|0   (default: auto; skipped if RBNX_BUILD_CLEAN=1 or RBNX_BUILD_FROM_SOURCE=1)
#   ROBONIX_IMAGE_TAG=<tag>            (default: dev-<arch>, e.g. dev-amd64 / dev-arm64)
#   ROBONIX_IMAGE_NAMESPACE=<ns>       (default: robonix-os)
#   ROBONIX_GHCR_MIRRORS=<csv>         (default: ghcr.nju.edu.cn,ghcr.m.daocloud.io,ghcr.io)
#   ROBONIX_DOCKER_MIRRORS=<csv>       (default: docker.m.daocloud.io,docker.1ms.run,dockerproxy.net)

robonix_arch_name() {
    case "$(uname -m)" in
        x86_64|amd64)   echo "amd64" ;;
        aarch64|arm64)  echo "arm64" ;;
        *)              uname -m ;;
    esac
}

robonix_ensure_local_base_image() {
    local dest="$1"
    local upstream="$2"
    local mirrors_raw="${ROBONIX_DOCKER_MIRRORS:-${ROBONIX_DOCKER_MIRROR:-docker.m.daocloud.io,docker.1ms.run,dockerproxy.net}}"
    local image_path="$upstream"
    local candidates=()

    if docker image inspect "$dest" >/dev/null 2>&1; then
        return 0
    fi

    if docker image inspect "$upstream" >/dev/null 2>&1; then
        echo "[docker-base] tagging cached $upstream as $dest"
        docker tag "$upstream" "$dest"
        return 0
    fi

    image_path="${image_path#docker.io/}"
    image_path="${image_path#registry-1.docker.io/}"
    if [[ "$image_path" != */* ]]; then
        image_path="library/$image_path"
    fi

    IFS="," read -r -a _mirror_items <<< "$mirrors_raw"
    for mirror in "${_mirror_items[@]}"; do
        mirror="${mirror#${mirror%%[![:space:]]*}}"
        mirror="${mirror%${mirror##*[![:space:]]}}"
        [[ -z "$mirror" ]] && continue
        mirror="${mirror%/}"
        candidates+=("${mirror}/${image_path}")
    done
    candidates+=("$upstream")

    for candidate in "${candidates[@]}"; do
        echo "[docker-base] pulling base candidate: $candidate"
        if docker pull "$candidate"; then
            docker tag "$candidate" "$dest"
            return 0
        fi
        echo "[docker-base] warning: failed to pull $candidate" >&2
    done

    echo "[docker-base] error: failed to prepare local base image $dest from $upstream" >&2
    echo "[docker-base]        set ROBONIX_DOCKER_MIRROR, ROBONIX_DOCKER_MIRRORS, or an explicit package base-image env" >&2
    return 1
}

robonix_ensure_prebuilt_image() {
    local dest="$1"
    local image_name="$2"
    local default_tag="dev-$(robonix_arch_name)"
    local tag="${3:-${ROBONIX_IMAGE_TAG:-$default_tag}}"
    local mode="${ROBONIX_PREBUILT_IMAGES:-auto}"
    local ns="${ROBONIX_IMAGE_NAMESPACE:-robonix-os}"
    local mirrors_raw="${ROBONIX_GHCR_MIRRORS:-ghcr.nju.edu.cn,ghcr.m.daocloud.io,ghcr.io}"

    if [[ "${RBNX_BUILD_CLEAN:-}" == "1" || "${RBNX_BUILD_FROM_SOURCE:-}" == "1" ]]; then
        return 1
    fi
    case "$mode" in
        0|false|no|off) return 1 ;;
        1|true|yes|on|auto) ;;
        *)
            echo "[docker-prebuilt] warning: unknown ROBONIX_PREBUILT_IMAGES=$mode, treating as auto" >&2
            ;;
    esac

    if docker image inspect "$dest" >/dev/null 2>&1; then
        echo "[docker-prebuilt] using local cached image $dest (set RBNX_BUILD_FROM_SOURCE=1 to rebuild)"
        return 0
    fi

    local candidates=()
    if [[ -n "${ROBONIX_IMAGE_REGISTRY:-}" ]]; then
        local reg="${ROBONIX_IMAGE_REGISTRY%/}"
        candidates+=("${reg}/${ns}/${image_name}:${tag}")
    else
        IFS="," read -r -a _ghcr_items <<< "$mirrors_raw"
        for mirror in "${_ghcr_items[@]}"; do
            mirror="${mirror#${mirror%%[![:space:]]*}}"
            mirror="${mirror%${mirror##*[![:space:]]}}"
            [[ -z "$mirror" ]] && continue
            mirror="${mirror%/}"
            candidates+=("${mirror}/${ns}/${image_name}:${tag}")
        done
    fi

    for candidate in "${candidates[@]}"; do
        echo "[docker-prebuilt] trying prebuilt image: $candidate"
        if docker pull "$candidate"; then
            docker tag "$candidate" "$dest"
            echo "[docker-prebuilt] tagged $candidate -> $dest"
            return 0
        fi
    done

    echo "[docker-prebuilt] prebuilt image $image_name:$tag not available; falling back to local docker build"
    return 1
}
