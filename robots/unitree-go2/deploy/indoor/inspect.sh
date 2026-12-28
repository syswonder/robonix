#!/usr/bin/env bash
# Report observed values. Never infer a movement permit from these samples.
set -eo pipefail
umask 077
source "$(dirname "$0")/runtime.sh"
go2_indoor_link
cd "$go2_root"
echo 'Read-only state check · 8 s'
file="$(bash scripts/capture_sport_state_readonly.sh 8 indoor | tail -1)"
python3 - "$file" <<'PY'
import json
from pathlib import Path
import sys

source = Path(sys.argv[1])
for stream in json.loads(source.read_text())["streams"]:
    for item in stream["states"]:
        print(stream["topic"], "mode", item["mode"], "marker", item["error_code"],
              "gait", item["gait_type"], "samples", item["samples"])
print(source)
PY
