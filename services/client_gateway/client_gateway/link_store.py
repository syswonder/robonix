from __future__ import annotations

import copy
import threading
from contextlib import contextmanager
from uuid import uuid4


class LinkStore:
    """Hold the directory state in memory; it resets when the process exits."""

    def __init__(self, deployment_id: str | None = None):
        self.deployment_id = deployment_id or str(uuid4())
        self._lock = threading.Lock()
        self._state = {"manual": {}, "managed": {}}

    def read(self) -> dict:
        with self._lock:
            return copy.deepcopy(self._state)

    @contextmanager
    def edit(self):
        with self._lock:
            working = copy.deepcopy(self._state)
            yield working
            self._state = working
