# SPDX-License-Identifier: MulanPSL-2.0
# Sequential register reads, not an atomic sensor snapshot. Values are raw PGI
# registers; force/speed are configured percentages, not measured force/speed.
int32 initialization_raw
int32 grip_status_raw
int32 position_raw
int32 io_mode_raw
int32 force_setpoint_percent
int32 target_position_raw
int32 speed_setpoint_percent
