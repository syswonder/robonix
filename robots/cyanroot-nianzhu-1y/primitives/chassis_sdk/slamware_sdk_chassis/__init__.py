"""Robonix chassis primitive for Slamtec Slamware bases (C++ SDK backend).

Layout: `core` (lifecycle and arbitration), `motion`, `navigation`,
`mapping`, `sensors` (contract rules), `config` with `defaults.yaml`
(configuration), `backend` (chassis interface), `fake` (fake chassis and
virtual clock), `provider` (Robonix binding). Behavior: spec/BEHAVIOR.md.
"""

PACKAGE_NAME = "robonix.primitive.slamtec.slamware_sdk.chassis"
__version__ = "0.1.0"
