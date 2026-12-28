# SPDX-License-Identifier: MulanPSL-2.0
"""Fresh left-eye RGB capture, same geometry as the deployed d1_camera.
This module has no device access until Camera is constructed.
"""
import threading
import time
import cv2


class Camera:
    def __init__(self, device):
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.frame = None
        self.error = None
        self.thread = None
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        try:
            if not self.cap.isOpened():
                raise RuntimeError('Cannot open camera')
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self.cap.set(cv2.CAP_PROP_FPS, 30)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.thread = threading.Thread(target=self._read, daemon=True)
            self.thread.start()
            if not self.ready.wait(5):
                raise RuntimeError('Camera startup timed out')
            self.snapshot()
        except BaseException:
            self.close()
            raise

    def _read(self):
        try:
            while not self.stop.is_set():
                ok, frame = self.cap.read()
                if not ok or frame is None or frame.shape != (480,1280,3):
                    raise RuntimeError('Expected side-by-side USB frame 1280x480')
                with self.lock:
                    self.frame = frame[:, :640].copy()
                    self.timestamp = time.monotonic()
                self.ready.set()
        except Exception as e:
            with self.lock:
                self.error = str(e)
            self.ready.set()

    def snapshot(self):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            if self.stop.is_set() or self.frame is None or time.monotonic()-self.timestamp > 1:
                raise RuntimeError('Missing or stale camera frame')
            return self.frame.copy(), self.timestamp

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=2)
        self.cap.release()
