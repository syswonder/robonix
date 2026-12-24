#!/usr/bin/env bash
# Build phase: create/refresh the package-local venv, install dependencies
# (including robonix-api from `rbnx path robonix-api`), then generate proto /
# gRPC stubs and MCP dataclasses for this package's contracts.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

CLEAN="${RBNX_BUILD_CLEAN:-}"
if [[ "$CLEAN" == "1" ]]; then
    echo "[hdu_cass_plc/build] clean: removing rbnx-build/"
    rm -rf rbnx-build
fi

PY="$PKG/.venv/bin/python"
if [[ ! -x "$PY" ]]; then
    echo "[hdu_cass_plc/build] creating package venv at $PKG/.venv"
    python3 -m venv "$PKG/.venv"
fi
# Some local pip configs point at an unreachable mirror. Probe the configured
# index quickly and fall back to public PyPI before pip starts hanging on it.
PIP_INDEX_URL_CFG="$("$PY" -m pip config get global.index-url 2>/dev/null || true)"
if [[ -n "$PIP_INDEX_URL_CFG" ]]; then
    if ! "$PY" - "$PIP_INDEX_URL_CFG" <<'PYEOF'
import socket, sys, urllib.parse
url = urllib.parse.urlparse(sys.argv[1])
host = url.hostname
port = url.port or (443 if url.scheme == "https" else 80)
try:
    if not host:
        raise OSError("no host")
    socket.create_connection((host, port), timeout=2).close()
except OSError:
    sys.exit(1)
PYEOF
    then
        echo "[build] configured pip index $PIP_INDEX_URL_CFG is unreachable; using https://pypi.org/simple" >&2
        export PIP_INDEX_URL="https://pypi.org/simple"
    fi
fi

# Install with the user's configured pip index; if that still fails, retry
# against public PyPI for the rest of this build.
PIP_FALLBACK=0
pip_install() {
    if [[ "$PIP_FALLBACK" == "0" ]] && "$PY" -m pip install --disable-pip-version-check "$@"; then
        return 0
    fi
    PIP_FALLBACK=1
    echo "[build] pip install failed with the configured index; retrying with https://pypi.org/simple" >&2
    "$PY" -m pip install --disable-pip-version-check --index-url https://pypi.org/simple "$@"
}

pip_install -e ".[dev]"
if API="$(rbnx path robonix-api 2>/dev/null)" && [[ -d "$API" ]]; then
    pip_install -e "$API"
fi

# Codegen must use the same interpreter/dependency versions as runtime.
export RBNX_CODEGEN_PYTHON="$PY"
rbnx codegen -p "$PKG" --mcp

# Syntax-only self-check: generated pb2 modules exist only after codegen.
"$PY" - "$PKG" <<'PYEOF'
import ast, pathlib, sys

root = pathlib.Path(sys.argv[1])
files = sorted((root / "hdu_cass_plc").rglob("*.py"))
for path in files:
    ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
print("[hdu_cass_plc] syntax check passed: %d files" % len(files))
PYEOF

echo "[hdu_cass_plc] build done"
