#!/usr/bin/env bash
# Bounded passive capture and the repository's existing time evidence workflow.
set -eo pipefail
umask 077
source "$(dirname "$0")/runtime.sh"
go2_indoor_link
base="$go2_root/logs/go2-readonly"
scripts="$go2_root/scripts"
mkdir -p "$base"
id="$base/identity-$(date -u +%Y%m%dT%H%M%S%NZ)"
run="$(mktemp -d "$base/clock.XXXXXX")"
echo "Collecting writer identity on $GO2_NETWORK_INTERFACE (30 s). Evidence in $id"
GO2_LOCATOR_PACKET_CAPTURE=YES GO2_LOCATOR_PACKET_LIMIT=60000 \
    GO2_LOCATOR_TCPDUMP_PRIVILEGE="${GO2_LOCATOR_TCPDUMP_PRIVILEGE:-PKEXEC}" \
    bash "$scripts/collect_go2_publisher_locators_readonly.sh" "$GO2_NETWORK_INTERFACE" "$id" 30
cat "$id/correlation.status.txt"
echo "Checking writer identity before and after a 75 s time probe. Evidence in $run"
check_writer() {
    bash "$scripts/verify_workstation_writer_identity_readonly.sh" --identity-evidence-dir "$id" \
        --receipt "$run/$1.json" --phase "$1-time-capture"
}
check_writer before
bash "$scripts/probe_go2_time_readonly.sh" "$run/probe" 75 | tee "$run/probe.log"
check_writer after
printf '%s\n' "$id" > "$run/identity-path.txt"
echo 'Review the probe. The following acknowledgement only approves this time correction.'
echo 'To accept, enter I_APPROVE_THIS_FIXED_OFFSET_FOR_WORKSTATION_NOMOTION'
read -r acknowledgement
python3 "$scripts/prepare_workstation_nomotion_offset_approval.py" \
    --session-id "go2-$(date -u +%Y%m%dT%H%M%S%NZ)" \
    --time-evidence-dir "$run/probe" --identity-evidence-dir "$id" --valid-for-seconds 3600 \
    --operator-ack "$acknowledgement" --output "$run/current-approval.json" | tee "$run/derive.log"
printf '%s\n' "$run/current-approval.json" > "$indoor/last-calibration"
echo "Calibration selected: $run/current-approval.json"
