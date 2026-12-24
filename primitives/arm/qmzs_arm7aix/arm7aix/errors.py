# SPDX-License-Identifier: MulanPSL-2.0
class Arm7AixError(Exception):
    """Base exception for the Arm7Aix SDK."""


class ConfigurationError(Arm7AixError):
    pass


class ConnectionError(Arm7AixError):
    pass


class StateError(Arm7AixError):
    pass


class CommunicationError(Arm7AixError):
    pass


class MotorFaultError(Arm7AixError):
    pass


class MotionError(Arm7AixError):
    pass


class IKError(MotionError):
    pass


class PathPlanningError(IKError):
    """A requested motion path is unreachable, discontinuous, or singular."""
