# Description: sole owner of camera and arm — a process should have only one camera pipeline and one controller session.
#
# Ported from agilex common/rig.py; the only difference: the arm class is also injected (arm_factory),
# because this deployment's arm is JAKA (jkrc direct), not Piper's CAN session. Camera/arm are exclusive hardware:
# a step calls acquire() before use, other steps get a clear error, and release() when done.
import threading

from common.camera import UndistortCamera


class Rig:
    def __init__(self, camera_factory, arm_factory, paths):
        """
        Args:
            camera_factory: no-arg callable returning a camera object (with get_frames/close).
            arm_factory: no-arg callable returning an arm session (see common/robot/jaka.py interface).
            paths: this deployment's artifact paths module (undistortion reads intrinsics files inside).
        """
        self._camera_factory = camera_factory
        self._arm_factory = arm_factory
        self._paths = paths
        self._lock = threading.Lock()
        self._owner: str | None = None
        self._released = False   # "end this step" was clicked: touch no hardware until the next acquire
        self._cam = None
        self._cam_error: str | None = None   # camera open failure reason (shown on the page)
        self._cam_undist: UndistortCamera | None = None
        self._arm = None

        # ---------- ownership ----------

    def acquire(self, owner: str, force: bool = False) -> None:
        """Claim ownership; raises RuntimeError if another step holds it (the page shows the message).

        Args:
            owner: step name.
            force: `True` = "force takeover" was clicked on the page, pushing out another step.
        """
        with self._lock:
            if self._owner and self._owner != owner and not force:
                raise RuntimeError(f"'{self._owner}' is using the camera/arm; go to that page and click 'end this step' first.")
            self._owner = owner
            self._released = False

    def release(self, owner: str) -> None:
        """Release hardware: close camera, disconnect arm, and stay closed until the next acquire.

        `_released` is required: MJPEG streams and page polling keep fetching frames, so without
        blocking it the camera reopens within milliseconds and "end this step" is useless (cannot free the camera before boot).
        """
        with self._lock:
            if self._owner not in (None, owner):
                raise RuntimeError(f"'{self._owner}' currently holds it and cannot be released by '{owner}'.")
            self._owner = None
            self._released = True
            self._cam_error = None   # restart: allow another attempt after the next acquire
            self._close_hardware()

    def released(self) -> bool:
        return self._released

    def owner(self) -> str | None:
        return self._owner

        # ---------- hardware (lazy) ----------

    def has_intrinsics(self) -> bool:
        return self._paths.CAMERA_MATRIX.exists() and self._paths.DIST_COEFFS.exists()

    def camera(self, raw: bool = False):
        """Get the camera.

        Args:
            raw: `True` = raw image (for intrinsics calibration — undistorting hides distortion);
                `False` = undistort when intrinsics exist (hand-eye and verify must match runtime).
        """
        with self._lock:
            if self._released:
                raise RuntimeError("camera/arm released via 'end this step' — do any action on a page to restart")
            if self._cam is None:
                # Do not retry per frame after a failed open: recreating the Orbbec UVC pipeline
                # hangs the device ("opens but produces no frames"). The reason stays in camera_error; restart the step to retry.
                if self._cam_error:
                    raise RuntimeError(self._cam_error)
                try:
                    self._cam = self._camera_factory()
                    self._cam_error = None
                except Exception as e:  # noqa: BLE001
                    self._cam_error = f"failed to open camera: {type(e).__name__}: {e}"
                    raise
            if raw:
                return self._cam
            if self._cam_undist is None and self.has_intrinsics():
                self._cam_undist = UndistortCamera(self._cam, self._paths.CAMERA_MATRIX,
                                                   self._paths.DIST_COEFFS)
            return self._cam_undist or self._cam

    def arm(self):
        """Get the arm session (JAKA controller direct)."""
        with self._lock:
            if self._released:
                raise RuntimeError("camera/arm released via 'end this step' — do any action on a page to restart")
            if self._arm is None:
                self._arm = self._arm_factory()
            return self._arm

    def drop_arm(self) -> None:
        """Disconnect the arm session (camera untouched)."""
        with self._lock:
            if self._arm is not None:
                self._arm.close()
                self._arm = None

    def _close_hardware(self) -> None:
        if self._cam is not None:
            self._cam.close()
            self._cam = None
            self._cam_undist = None
        if self._arm is not None:
            self._arm.close()
            self._arm = None

            # ---------- status ----------

    def status(self) -> dict:
        return {
            "owner": self._owner,
            "released": self._released,
            "camera_open": self._cam is not None,
            "arm_open": self._arm is not None,
            "arm_port": "JAKA controller direct",
            "has_intrinsics": self.has_intrinsics(),
            "camera_error": self.camera_error(),
        }

    def camera_error(self) -> str | None:
        """Latest camera error (open failure or persistent frame failure); None when normal.

        The page uses it to turn "no image" into a readable message.
        """
        return self._cam_error or getattr(self._cam, "last_error", None)
