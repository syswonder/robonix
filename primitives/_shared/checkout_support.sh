#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Export the verified tree so uv never builds from a mutable checkout.
set -euo pipefail
# A caller running from a Git hook can export its own index and object paths.
unset GIT_DIR GIT_COMMON_DIR GIT_INDEX_FILE GIT_WORK_TREE GIT_OBJECT_DIRECTORY GIT_ALTERNATE_OBJECT_DIRECTORIES
url=https://github.com/mikequ95/nova5-support.git
tag=refs/tags/v0.3.0
expected=5ffffd5f2230e750bd5809d8dfc9936bec014480
stage=${1:?Expected a temporary build directory}
if [[ -v NOVA5_SUPPORT_SOURCE ]]; then
    source_dir=$NOVA5_SUPPORT_SOURCE
    if [[ $source_dir != /* || ! -e $source_dir/.git || ! -f $source_dir/pyproject.toml ]]; then
        echo 'NOVA5_SUPPORT_SOURCE must be an absolute path to a nova5-support checkout.' >&2
        exit 1
    fi
    # Use a private object store and index. The developer's index stays untouched.
    repo="$stage/snapshot.git"
    git init -q --bare "$repo"
    git -C "$source_dir" --git-dir="$repo" --work-tree="$source_dir" -c core.excludesFile=/dev/null add -A
    actual=$(git --git-dir="$repo" write-tree)
else
    repo="${XDG_CACHE_HOME:-$HOME/.cache}/robonix/nova5-support/$expected.git"
    if ! git --git-dir="$repo" show-ref --verify --quiet "$tag" 2>/dev/null; then
        if [[ ${UV_OFFLINE:-0} != 0 && ${UV_OFFLINE:-0} != false ]]; then
            echo "No cached nova5-support $tag. Set NOVA5_SUPPORT_SOURCE to a verified checkout." >&2
            exit 1
        fi
        git init -q --bare "$repo"
        git --git-dir="$repo" fetch -q --no-tags --depth=1 "$url" "$tag:$tag"
    fi
    actual=$(git --git-dir="$repo" rev-parse --verify "$tag^{tree}")
fi
if [[ $actual != "$expected" ]]; then
    echo "Unexpected nova5-support tree $actual. Expected $expected for $tag." >&2
    exit 1
fi
mkdir "$stage/nova5-support"
git --git-dir="$repo" archive "$expected" | tar -x -C "$stage/nova5-support"
