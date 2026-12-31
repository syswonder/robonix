#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
revision=c47dc8b6e35e441338eae50dabdd727311ad9343
digest=95d1b5f50803f380d6949b384421c726f85a0c0412474f320a5fa1e267e78b23
scene=assets/environments/scenesmith_house_187
repo=.cache/assets.git
git init --bare -q "$repo"
if [[ $# != 0 ]]; then
  git -C "$repo" fetch --depth=1 "$(realpath "$1")" "$revision"
elif ! git -C "$repo" cat-file -e "$revision" 2>/dev/null; then
  git -C "$repo" config remote.origin.url https://github.com/syswonder/robot-deep_robotics-lite3.git
  git -C "$repo" fetch --depth=1 --filter=blob:none origin "$revision"
  # Fetch the viewer, robot and patches in one request, without the old scene.
  git -C "$repo" ls-tree -r "$revision" sim/web3d sim/patches |
    awk -v scene="sim/web3d/$scene/" 'index($4, scene) != 1 {print $3}' |
    git -C "$repo" fetch --quiet --no-tags --stdin origin
fi
stage=$(mktemp -d "$PWD/.cache/stage.XXXXXXXX")
trap 'rm -rf "$stage"' EXIT
git -C "$repo" --work-tree="$stage" restore --source="$revision" --worktree -- \
  sim/web3d sim/patches ":(exclude)sim/web3d/$scene"
(
  cd "$stage"
  find sim -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum -c <(echo "$digest  -")
)
cp -R "$stage/sim/"{web3d,patches} .cache/

# Cache the public House 187 mesh bundle by digest across deployments.
url="https://hub.robonix.cn/download/robot-assets/sim_scene/agilex-ranger-piper-mujoco-scenesmith-house-187/v1/agilex-ranger-piper-mujoco-scenesmith-house-187-v1.zip"
sha256=d8513cee508682a691598f103c5a4e58c7a8164445d1888a9527c0e86b949c5f
cache=${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}
archive="$cache/$sha256.zip"
mkdir -p "$cache"
if [[ ! -f "$archive" ]] || ! echo "$sha256  $archive" | sha256sum --status -c -; then
  echo "Downloading SceneSmith House 187 from Robonix Hub"
  partial=$(mktemp "$cache/house-187.XXXXXXXX")
  trap 'rm -f "$partial"; rm -rf "$stage"' EXIT
  curl -fsSL --retry 3 --connect-timeout 15 --max-time 1200 -o "$partial" "$url"
  echo "$sha256  $partial" | sha256sum -c -
  mv "$partial" "$archive"
fi
python3 -m zipfile -e "$archive" "$stage"
mkdir -p ".cache/web3d/$scene"
cp -R "$scene/." "$stage/$scene/meshes" ".cache/web3d/$scene/"
