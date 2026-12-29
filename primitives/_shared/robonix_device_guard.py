# SPDX-License-Identifier: MulanPSL-2.0
"""Local exclusion for programs controlling the same installation."""
from contextlib import contextmanager, ExitStack
import fcntl
import hashlib
import json
import math
import os
import re
import stat


def trusted_json(path):
    """Hash the bytes we parsed, before any controller defaults are filled in."""
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as stream:
        info = os.fstat(fd)
        if (not stat.S_ISREG(info.st_mode) or info.st_uid not in (0, os.geteuid())
                or info.st_mode & 0o022):
            raise ValueError("Use a trusted JSON file without group or other writes")
        data = stream.read()
    return json.loads(data), hashlib.sha256(data).hexdigest()


def check_arm_installation(config, *, motion_enabled):
    """Validate a shared installation without importing the arm or vision stack."""
    def vector(section, key, size):
        values = section.get(key) if isinstance(section, dict) else None
        if (not isinstance(values, list) or len(values) != size
                or any(type(x) not in (int, float) or not math.isfinite(x) for x in values)):
            raise ValueError(f"Expected {size} finite numbers in {key}")
        return values

    vector(config.get("tcp"), "flange_to_tcp_mm_deg", 6)
    if not motion_enabled:
        return
    motion = config.get("motion")
    if not isinstance(motion, dict) or "motion_enabled" in config:
        raise ValueError("Expected a shared motion configuration")
    if motion.get("enabled") is not True:
        raise ValueError("Shared motion requires motion.enabled=true")
    for prefix in ("", "tcp_"):
        minimum, maximum = prefix + "workspace_min_mm", prefix + "workspace_max_mm"
        if prefix and minimum not in motion and maximum not in motion:
            continue
        low = vector(motion, minimum, 3)
        high = vector(motion, maximum, 3)
        if any(a >= b for a, b in zip(low, high)):
            raise ValueError(f"Expected {minimum} < {maximum}")


class Unavailable(RuntimeError):
    pass


class Busy(RuntimeError):
    pass


class Guard:
    """Hold a device or task lock and serialize operations across devices."""

    def __init__(self, directory, device="arm", *, require_task_owner=False):
        if device not in ("arm", "gripper", "task"):
            raise ValueError("Unsupported device lock")
        self._device = device
        self._peer = "gripper" if device == "arm" else "arm"
        self._require_task_owner = device == "task" or require_task_owner
        self._resources = ExitStack()
        self._pending = ExitStack()
        self._resources.enter_context(self._pending)
        try:
            self._dir = os.open(directory, os.O_DIRECTORY | os.O_NOFOLLOW)
            self._resources.callback(os.close, self._dir)
            info = os.fstat(self._dir)
            if info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) != 0o700:
                raise ValueError("operation_dir must be owned by this user with mode 0700")
            if device == "task":
                self._resources.enter_context(self._lock("task.lock"))
            else:
                # A crashed provider can leave a valid-looking session on disk.
                with self.operation():
                    self._device_lock = self._resources.enter_context(self._lock(f"{device}.lock"))
                    self._device_lock.truncate(0)
        except BaseException:
            self.close()
            raise

    def close(self):
        self._resources.close()

    def _open(self, name, flags):
        fd = os.open(name, flags | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600, dir_fd=self._dir)
        info = os.fstat(fd)
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                or info.st_nlink != 1 or info.st_mode & 0o077):
            os.close(fd)
            raise Unavailable(f"Expected a private regular file for {name}")
        return fd

    @contextmanager
    def _lock(self, name):
        with os.fdopen(self._open(name, os.O_CREAT | os.O_RDWR), "r+b") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise Busy(f"Another process holds {name}") from exc
            yield lock

    def publish_session(self, session, digest):
        # Peers read this record only while the lifetime lock is still held.
        self._device_lock.seek(0)
        self._device_lock.write(f"{session} {digest}".encode("ascii"))
        self._device_lock.truncate()
        self._device_lock.flush()

    def _exists(self, name):
        try:
            os.stat(name, dir_fd=self._dir, follow_symlinks=False)
        except FileNotFoundError:
            return False
        return True

    def _held(self, name):
        # Standalone clients cannot recheck both devices before a new task.
        if not self._require_task_owner:
            return self._exists(name)
        return self._locked(name)

    def _locked(self, name):
        # A file can survive a crash. Its kernel lock cannot.
        try:
            fd = self._open(name, os.O_RDONLY)
        except FileNotFoundError:
            return False
        with os.fdopen(fd, "rb") as stream:
            try:
                fcntl.flock(stream, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                return True
            return False

    def peer_active(self):
        return self._locked(self._peer + ".lock")

    def _unconfirmed(self):
        return self._held("arm.unconfirmed") or self._held("gripper.unconfirmed")

    def pending(self):
        return self._held("pending") or self._unconfirmed()

    def in_use(self):
        return self.pending() or self._exists("owner")

    def mark_pending(self, *, stop_failed=False):
        if stop_failed:
            name = f"{self._device}.unconfirmed"
            if not self._held(name):
                self._resources.enter_context(self._lock(name))
            return
        self._pending.enter_context(self._lock("pending"))
        if self._unconfirmed():
            self.complete()
            raise Unavailable("A device stop is unconfirmed. Inspect the installation")

    def complete(self):
        os.unlink("pending", dir_fd=self._dir)
        self._pending.close()

    def operation(self):
        return self._lock("operation.lock")

    def _owner(self):
        try:
            fd = self._open("owner", os.O_RDONLY)
        except FileNotFoundError:
            return None
        with os.fdopen(fd, "rb") as stream:
            owner = stream.read(130).removesuffix(b"\n")
        if not re.fullmatch(rb"[a-zA-Z0-9._-]{1,128}", owner):
            raise Unavailable("Invalid task owner")
        return owner.decode("ascii")

    def check_command(self, context, required, session, digest):
        """Check the caller's last observation under the shared operation lock."""
        if self._unconfirmed():
            raise Unavailable("A device stop is unconfirmed. Inspect the installation")
        metadata = context.invocation_metadata() if context is not None else ()

        def values(name):
            return [v for k, v in metadata if k == "x-robonix-" + name]

        owner = self._owner()
        if owner is None:
            if required or values("task-id"):
                raise Unavailable("No task owns this installation")
        elif values("task-id") != [owner]:
            raise Unavailable("Command does not match the current task owner")

        own = values(self._device + "-session")
        expected = values(self._peer + "-session")
        hashes = values("config-sha256")
        if not (owner or own or expected or hashes):
            return
        if own != [session] or not session:
            raise Unavailable("Device session changed or missing")
        if hashes != [digest]:
            raise Unavailable("Installation does not match the task")
        if not expected:
            if owner and (self._exists("task.lock") or self._exists(self._peer + ".lock")):
                raise Unavailable("Missing peer session for shared task")
            return
        if len(expected) != 1:
            raise Unavailable("Expected one peer session")
        self._check_session(self._peer, expected[0], digest)

    def _check_session(self, device, expected, digest):
        with os.fdopen(self._open(device + ".lock", os.O_RDONLY), "rb") as stream:
            try:
                fcntl.flock(stream, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                if expected and stream.read(256) == f"{expected} {digest}".encode():
                    return
            raise Unavailable("Peer session changed or unavailable")

    def _check_owner(self, task_id, claim=False, previous=None):
        if self._device != "task" or not re.fullmatch(r"[a-zA-Z0-9._-]{1,128}", task_id):
            raise ValueError("Invalid task owner")
        if self.pending():
            raise Unavailable("Unresolved operation requires physical review")
        owner = self._owner()
        if claim:
            if owner is not None and owner != previous:
                raise Busy("Another task owns this installation")
        elif owner != task_id:
            raise Unavailable("Installation owner changed during the task")

    def check_task(self, task_id, *, claim=False, previous=None):
        with self.operation():
            self._check_owner(task_id, claim, previous)
            if claim:
                if previous and self._owner() == previous:
                    os.unlink("owner", dir_fd=self._dir)
                fd = self._open("owner", os.O_WRONLY | os.O_CREAT | os.O_EXCL)
                with os.fdopen(fd, "w", encoding="ascii") as stream:
                    stream.write(task_id)
                    stream.flush()
                    os.fsync(fd)
                os.fsync(self._dir)

    @contextmanager
    def finish_action(self, task_id, arm, gripper, digest, *, release):
        def verify():
            self._check_owner(task_id)
            self._check_session("arm", arm, digest)
            self._check_session("gripper", gripper, digest)

        with self.operation():
            verify()
            yield
            # A provider can exit or mark a stop unconfirmed during the journal sync.
            verify()
            if release:
                os.unlink("owner", dir_fd=self._dir)
                os.fsync(self._dir)
