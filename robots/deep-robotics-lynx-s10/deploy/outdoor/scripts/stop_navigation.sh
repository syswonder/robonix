#!/usr/bin/env bash
# Run on the Lynx: stop the outdoor navigation services completely, leaving no half-stopped state.
set -uo pipefail
cd "$(dirname "$0")/.."
source scripts/environment.sh >/dev/null 2>&1

wrapper='scripts/start_navigation[.]py'
boot='rbnx[ ]boot'
leftovers='start_navigation[.]py|rbnx[ ]boot|robonix[-]atlas|robonix[-]soma|robonix[-]executor|outdoor_nav[.]|localization_outdoor|outdoor_mapping|scene_service'
self_pid=$$

remaining() {
  ps -eo pid=,args= | awk -v me="$self_pid" '$1 != me' | grep -E "$leftovers" | grep -v grep
}

if pgrep -f "$wrapper" >/dev/null; then
  pkill -INT -f "$wrapper" || true
  for _ in $(seq 1 30); do
    pgrep -f "$wrapper" >/dev/null || break
    sleep 2
  done
fi
if [ -f rbnx-boot/state.json ] || pgrep -f "$boot" >/dev/null; then
  timeout 90 rbnx shutdown -f robonix_manifest.yaml || true
fi
sleep 2
left=$(remaining)
if [ -n "$left" ]; then
  echo 'Some processes are still running (not forcibly killed; check manually):' >&2
  echo "$left" >&2
  exit 1
fi
if [ -f rbnx-boot/state.json ]; then
  echo 'Services stopped, but rbnx-boot/state.json remains; the next start will be refused.' >&2
  exit 2
fi
echo 'Services fully stopped.'
