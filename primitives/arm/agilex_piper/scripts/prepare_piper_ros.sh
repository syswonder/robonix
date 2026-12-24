#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail

# This checkout is generated under rbnx-build, never committed to Robonix.
CHECKOUT="$1"
PATCH="$2"
REF=017ffefa64511bc6325bd77ddc4e16065c152051
REPO=https://github.com/agilexrobotics/piper_ros.git

if [[ ! -d "$CHECKOUT/.git" ]]; then
    mkdir -p "$(dirname "$CHECKOUT")"
    git init --quiet "$CHECKOUT"
    git -C "$CHECKOUT" remote add origin "$REPO"
fi
if [[ "$(git -C "$CHECKOUT" remote get-url origin)" != "$REPO" ]]; then
    echo "[piper_ros] unexpected origin in $CHECKOUT" >&2
    exit 2
fi
if ! git -C "$CHECKOUT" cat-file -e "$REF^{commit}" 2>/dev/null; then
    git -C "$CHECKOUT" fetch --quiet --depth 1 origin "$REF"
fi
if ! git -C "$CHECKOUT" rev-parse --verify HEAD >/dev/null 2>&1; then
    git -C "$CHECKOUT" checkout --quiet --detach "$REF"
fi
if [[ "$(git -C "$CHECKOUT" rev-parse HEAD)" != "$REF" ]]; then
    echo "[piper_ros] unexpected revision; run a clean build" >&2
    exit 2
fi
# Compare the actual checkout with the exact pinned tree plus our patch.
EXPECTED_INDEX="$CHECKOUT/.git/robonix-expected-index"
GIT_INDEX_FILE="$EXPECTED_INDEX" git -C "$CHECKOUT" read-tree "$REF"
GIT_INDEX_FILE="$EXPECTED_INDEX" git -C "$CHECKOUT" apply --cached "$PATCH"

if [[ -z "$(git -C "$CHECKOUT" status --porcelain)" ]]; then
    git -C "$CHECKOUT" apply "$PATCH"
fi
if ! GIT_INDEX_FILE="$EXPECTED_INDEX" git -C "$CHECKOUT" diff --quiet -- || \
    [[ -n "$(GIT_INDEX_FILE="$EXPECTED_INDEX" git -C "$CHECKOUT" ls-files --others --exclude-standard)" ]]; then
    echo "[piper_ros] cached checkout differs from the expected patch; run a clean build" >&2
    exit 3
fi
