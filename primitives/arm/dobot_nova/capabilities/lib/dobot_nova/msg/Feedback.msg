# SPDX-License-Identifier: MulanPSL-2.0
# One validated feedback packet. received_at is host CLOCK_MONOTONIC seconds,
# usable only by consumers on the same machine. Controller timestamp is raw.
# The calibration-only flange pose is User0/Tool0, mm and fixed XYZ degrees.
uint64 sequence
float64 received_at
uint64 controller_timestamp
float64[6] flange_pose_mm_deg
int32 mode
bool enabled
# Keep the speed-checked result at wire field 7 for existing readers.
bool stationary
bool error
# Capture also requires a continuous window of actual flange poses.
bool capture_idle
# On enabled idle samples with zero targets, stop checks use actual joints.
# Normal motion checks require all three vectors.
float64[] tcp_linear_mm_s
float64[] joint_position_deg
float64[] joint_speed_deg_s
