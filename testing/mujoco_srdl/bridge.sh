#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0

bridge_ready() {
    curl -fsS --max-time 2 http://127.0.0.1:8766/health | python3 -c '
import json, sys
health = json.load(sys.stdin)
ready = (health.get("backend") == "native" and health.get("runtimeConnected")
         and health.get("environment") == sys.argv[1] and health["frames"]["state"] > 0)
sys.exit(not ready)
' "$SIM_ENVIRONMENT"
}
