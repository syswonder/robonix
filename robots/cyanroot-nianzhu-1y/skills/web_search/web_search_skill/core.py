"""Search flow: query cleaning, daily cap, overall deadline, one log line per call."""
from __future__ import annotations

import datetime as dt
import logging
import threading
import time
from typing import Callable

from .backend import Backend, BackendError
from .config import Config
from .text import clean_query, format_results

# One sentence for every failure, so the model cannot tell causes apart and
# has nothing to retry on; the cause goes to the log.
FAIL_TEXT = "offline"

log = logging.getLogger("web_search_skill")


class DailyCap:
    """Counts requests sent; the count resets at midnight in the given zone.

    Memory only: a restart starts a fresh count.
    """

    def __init__(self, cap: int, tz: dt.tzinfo, now: Callable[[], float] = time.time) -> None:
        self._cap = cap
        self._tz = tz
        self._now = now
        self._day: dt.date | None = None
        self._used = 0
        self._lock = threading.Lock()

    def take(self) -> bool:
        with self._lock:
            day = dt.datetime.fromtimestamp(self._now(), self._tz).date()
            if day != self._day:
                self._day, self._used = day, 0
            if self._used >= self._cap:
                return False
            self._used += 1
            return True


def call_with_deadline(fn: Callable[[str], list], arg: str, timeout_s: float) -> list:
    """Run fn(arg) on a daemon thread and wait at most timeout_s.

    urllib's own timeout does not cover the DNS lookup; waiting here does.
    A thread stuck past the deadline is abandoned and dies with the process.
    """
    box: dict = {}
    done = threading.Event()

    def run() -> None:
        try:
            box["value"] = fn(arg)
        except BaseException as e:  # noqa: BLE001 - handed to the caller
            box["error"] = e
        finally:
            done.set()

    threading.Thread(target=run, name="web-search-request", daemon=True).start()
    if not done.wait(timeout_s):
        raise TimeoutError
    if "error" in box:
        raise box["error"]
    return box["value"]


class WebSearch:
    def __init__(self, cfg: Config, backend: Backend | None,
                 now: Callable[[], float] = time.time) -> None:
        self._cfg = cfg
        self._backend = backend
        self._cap = DailyCap(cfg.daily_cap, cfg.tz, now)

    def search(self, query: str) -> tuple[bool, str]:
        """Returns (success, text). Blocking; safe to call from many threads."""
        started = time.monotonic()
        q = clean_query(query, self._cfg.max_query_chars)
        ok, text, why = self._run(q)
        ms = int((time.monotonic() - started) * 1000)
        log.info("search ok=%d ms=%d query=%r%s", ok, ms, q, f" why={why}" if why else "")
        return ok, text

    def _run(self, q: str) -> tuple[bool, str, str]:
        if not q:
            return False, FAIL_TEXT, "empty query"
        if self._backend is None:
            return False, FAIL_TEXT, f"no api key in ${self._cfg.api_key_env}"
        if not self._cap.take():
            return False, FAIL_TEXT, "daily cap reached"
        try:
            results = call_with_deadline(self._backend.search, q, self._cfg.timeout_s)
        except TimeoutError:
            return False, FAIL_TEXT, "timeout"
        except BackendError as e:
            return False, FAIL_TEXT, str(e)
        except Exception as e:  # noqa: BLE001 - a backend bug must not reach the model
            return False, FAIL_TEXT, f"backend {type(e).__name__}"
        return True, format_results(results, self._cfg.tz, self._cfg.max_text_chars), ""
