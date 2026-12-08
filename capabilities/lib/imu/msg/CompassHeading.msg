# SPDX-License-Identifier: MulanPSL-2.0

# One heading sample produced by a compass-equipped IMU. The stamp is the
# sample time in the provider's clock. frame_id identifies the IMU body frame;
# use the mounting transform to obtain a vehicle heading.
std_msgs/Header header

# The heading reference is independent of the mounting frame. For a
# north-referenced sample, zero is the named north direction and positive
# angles are counterclockwise viewed from above (west is +pi/2).
# A device reference uses its own zero, with the same positive direction.
uint8 REFERENCE_UNKNOWN = 0
uint8 REFERENCE_DEVICE = 1
uint8 REFERENCE_MAGNETIC_NORTH = 2
uint8 REFERENCE_TRUE_NORTH = 3
uint8 reference

# Angle in radians in [-pi, pi). NaN means unavailable; no frozen samples
# are published as fresh data.
float64 heading_rad

# Heading variance, in rad^2; NaN when unavailable.
float64 variance_rad2
