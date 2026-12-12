"""ROS coordinate transforms for timestamped perception data."""

from __future__ import annotations

from .errors import CommandError


class Transforms:
    def __init__(self):
        self.buffer = None
        self.listener = None

    def start(self):
        from rclpy.duration import Duration
        from tf2_ros import Buffer, TransformListener
        from robonix_api.ros import RosBackend

        self.buffer = Buffer(cache_time=Duration(seconds=60))
        self.listener = TransformListener(self.buffer, RosBackend.get().node)

    def close(self):
        if self.listener is not None:
            self.listener.unregister()
        self.listener = None
        self.buffer = None

    def lookup(self, source: str, target: str, sec: int, nanosec: int):
        if self.buffer is None:
            raise CommandError(503, "Coordinate transforms are unavailable")
        from rclpy.duration import Duration
        from rclpy.time import Time
        from tf2_ros import TransformException

        try:
            transform = self.buffer.lookup_transform(
                target, source, Time(seconds=sec, nanoseconds=nanosec),
                timeout=Duration(seconds=0.15),
            ).transform
        except TransformException as exc:
            raise CommandError(503, "Coordinate transform unavailable for the sample time") from exc
        return {
            "source_frame": source, "target_frame": target,
            "stamp": {"sec": sec, "nanosec": nanosec},
            "translation": {axis: float(getattr(transform.translation, axis)) for axis in "xyz"},
            "rotation": {axis: float(getattr(transform.rotation, axis)) for axis in "xyzw"},
        }
