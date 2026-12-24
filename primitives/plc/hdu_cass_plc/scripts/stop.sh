#!/usr/bin/env bash
# Extra package-local cleanup hook.
#
# This script does NOT replace the Driver CMD_SHUTDOWN handler: the real
# session close (0x0A handshake -> wait for PLC FIN, plus POWER_OFF before
# close when shutdown_power_off is enabled) is implemented in
# hdu_cass_plc.main's on_shutdown and triggered by CMD_SHUTDOWN. This hook is
# idempotent and only reports leftover processes owned by this package.
set -euo pipefail

INSTANCE="${RBNX_INSTANCE_NAME:-}"

# After CMD_SHUTDOWN the process should have exited; match the actual started
# command line (`python -u -m hdu_cass_plc.main`) without killing other
# instances. Note: the pattern is process-wide; operators should check the
# instance context before acting.
if pgrep -af "[h]du_cass_plc\.main" >/dev/null 2>&1; then
  if [ -n "$INSTANCE" ]; then
    echo "[hdu_cass_plc] stop: hdu_cass_plc.main process still running (instance $INSTANCE)." >&2
    echo "  It may be waiting for the PLC FIN; inspect/stop manually if it persists." >&2
  else
    echo "[hdu_cass_plc] stop: hdu_cass_plc.main process still running." >&2
  fi
fi

exit 0
