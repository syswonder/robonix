"""CASS control cabinet semantic layer primitive (gRPC + MCP).

The entry point is in :mod:`hdu_cass_plc.main`. The mode of all five contracts is
``rpc``; over transport, get_state / move / home provide both gRPC and MCP, while
power_on / power_off provide only MCP.

This package only handles coordinates and units; AA55 framing, CRC, and payload
encoding/decoding are all in :mod:`hdu_cass_plc.plc_sdk` (standard protocol component,
read-only, not modified), connection management is in :mod:`hdu_cass_plc.link`, invoked
directly in-process with no network hop.
Coordinate conversion (forward / inverse kinematics) is in the PLC; this package does
no kinematics computation.
"""

__all__ = []
