#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
CLEAN="${RBNX_BUILD_CLEAN:-}"
FLAGS=(--mcp --ros2)
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)

probe_java17() {
  if [ -n "${JAVA_HOME:-}" ] && [ -x "$JAVA_HOME/bin/java" ]; then
    local major
    major="$("$JAVA_HOME/bin/java" -version 2>&1 | sed -n 's/.*version "\([0-9]*\).*/\1/p' | head -n 1)"
    if [ "$major" = "17" ]; then
      printf '%s\n' "$JAVA_HOME"
      return 0
    fi
  fi
  for candidate in /usr/lib/jvm/java-17* "$HOME"/.local/share/jdks/jdk-17.*; do
    if [ -x "$candidate/bin/java" ]; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done
  return 1
}

JAVA17_HOME="${JAVA17_HOME:-$(probe_java17 || true)}"
if [ -z "$JAVA17_HOME" ] || [ ! -x "$JAVA17_HOME/bin/java" ]; then
  echo "[minecraft-mod/build] JDK 17 not found; set JAVA17_HOME" >&2
  exit 1
fi
export JAVA_HOME="$JAVA17_HOME"
export PATH="$JAVA_HOME/bin:$PATH"

VENV="$PKG/rbnx-build/codegen-venv"
# A system Python upgrade can leave an executable venv with incompatible deps.
if [ -f "$VENV/pyvenv.cfg" ] && ! python3 - "$VENV/pyvenv.cfg" <<'PY_VERSION'
import pathlib, sys
configured = next(line.split("=", 1)[1].strip() for line in pathlib.Path(sys.argv[1]).read_text().splitlines() if line.startswith(("version =", "version_info =")))
sys.exit(0 if configured.split(".")[:2] == [str(sys.version_info.major), str(sys.version_info.minor)] else 1)
PY_VERSION
then
  echo "[build] Python version changed; preserving old venv and rebuilding"
  mv "$VENV" "$VENV.backup.$(date +%Y%m%d%H%M%S)"
fi
if [ ! -x "$VENV/bin/python3" ]; then
  echo "[minecraft-mod/build] create codegen venv"
  python3 -m venv --system-site-packages "$VENV"
fi
if ! "$VENV/bin/python3" -c 'import sys, grpc_tools.protoc, yaml, numpy, PIL; from mcp.server.fastmcp import FastMCP; __import__("tomllib" if sys.version_info >= (3, 11) else "tomli")' 2>/dev/null; then
  echo "[minecraft-mod/build] install Python runtime/codegen deps"
  "$VENV/bin/python3" -m pip install grpcio-tools "mcp>=1.28.1,<2" \
    "pyyaml>=6" "numpy>=1.26" "pillow>=10" "tomli>=2; python_version < '3.11'"
fi
export PATH="$VENV/bin:$PATH"

echo "[minecraft-mod/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

echo "[minecraft-mod/build] provider smoke tests"
PYTHONPATH="$(rbnx path robonix-api):$PKG:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}" \
  "$VENV/bin/python3" -m unittest discover -s "$PKG/tests" -v

echo "[minecraft-mod/build] Forge jar, JUnit tests, and GameTest compilation"
# Gradle also caches missing modules. Recheck metadata on a CI retry.
gradle_flags=()
if [[ "${RBNX_FORGE_REFRESH:-}" == 1 ]]; then
  gradle_flags+=(--refresh-dependencies)
fi
"$PKG/gradlew" -p "$PKG" "${gradle_flags[@]}" build test compileGameTestJava

echo "[minecraft-mod/build] done"
