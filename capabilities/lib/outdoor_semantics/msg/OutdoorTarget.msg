# SPDX-License-Identifier: MulanPSL-2.0
# Target ID is scoped to the active map and version.
string target_id
string name
# One of poi, region, or road.
string kind
bool enabled
# Representative coordinates in metres east and north for spatial reasoning.
bool position_known
float64 x
float64 y
