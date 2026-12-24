# Description: OrbCamera — wraps camera/orb_camera.py (pyorbbecsdk direct to Gemini 336L,
# pinned at 1280x720, same convention as the runtime camera primitive) in the camera
# interface the station expects.
#
# Same role as agilex piper/vision/camera.py's OrbCamera; only the implementation source
# differs: it reuses the stream code already validated by this deployment's legacy CLI tool
# instead of duplicating the SDK calls.
#
# Why an extra layer: MJPEG streams (Flask long-lived threads) and /state polling fetch frames
# concurrently, and pipeline.wait_for_frames is not reentrant. So it locks internally; page drawing uses peek()
# to read the latest frame without consuming another SDK frame.
import threading

from camera import orb_camera


class OrbCamera:
    """Satisfies the FrameSource protocol (get_frames/close); errors are kept in last_error for the page."""

    def __init__(self):
        self.last_error: str | None = None
        self._lock = threading.Lock()
        self._latest = None
        self._pipeline = None
        try:
            self._pipeline = orb_camera.open_camera(color=True, depth=False)
        except Exception as e:  # noqa: BLE001
            # Same approach as agilex: keep the open failure reason here so the page shows it instead of hanging.
            # (When udev permissions block the device or another process holds it, this is the human-readable message.)
            self.last_error = f"failed to open camera: {type(e).__name__}: {e}"

    def get_frames(self) -> dict:
        if self._pipeline is None:
            return {"color": None, "depth": None}
        try:
            with self._lock:
                frames = orb_camera.get_frames(self._pipeline)
        except Exception as e:  # noqa: BLE001
            self.last_error = f"failed to get frames: {type(e).__name__}: {e}"
            return {"color": None, "depth": None}
        if frames.get("color") is not None:
            self.last_error = None
            self._latest = frames["color"]
        return frames

    def peek(self) -> object | None:
        """Latest successfully captured color frame (does not trigger an SDK fetch)."""
        return self._latest

    def close(self) -> None:
        if self._pipeline is not None:
            try:
                orb_camera.close_camera(self._pipeline)
            finally:
                self._pipeline = None
