#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
revision=c47dc8b6e35e441338eae50dabdd727311ad9343
digest=01af00523736fd48635ae6de7089afa1173585ee484c2d6106fad12d826f8bb1
mkdir -p .cache
repo=${1:-.cache/assets.git}
if [[ $# == 0 ]]; then
  git init --bare -q "$repo"
  git -C "$repo" fetch --depth=1 https://github.com/syswonder/robot-deep_robotics-lite3.git "$revision"
fi
git -C "$repo" archive --format=tar "$revision" sim/web3d sim/patches > .cache/assets.tar
echo "$digest  .cache/assets.tar" | sha256sum -c -
tar -xf .cache/assets.tar --strip-components=1 -C .cache
