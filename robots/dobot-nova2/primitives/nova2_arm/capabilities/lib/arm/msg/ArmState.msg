# Acquisition time is Unix seconds, not time of delivery. Use instance_id
# to reject observations from a previous provider process.
# control_source: EXTERNAL or UNKNOWN. Only EXTERNAL permits external commands.
# drive_state: ENABLED, DISABLED, NOT_APPLICABLE or UNKNOWN.
# motion_state: IDLE, EXECUTING or UNKNOWN. fault_state: CLEAR, PRESENT or UNKNOWN.
# Unrecognized values are unknown, never evidence of readiness.
# When pose_valid, position_m (xyz) and the unit quaternion describe
# controlled_frame_id in frame_id. Otherwise ignore both pose arrays.
# Positions and optional velocities follow joint_names in radians and rad/s.
string instance_id
float64 sampled_at_unix_s
string control_source
string drive_state
string motion_state
string fault_state
string[] faults
string frame_id
string controlled_frame_id
bool pose_valid
float64[] position_m
float64[] quaternion_xyzw
string[] joint_names
float64[] positions_rad
float64[] velocities_rad_s
