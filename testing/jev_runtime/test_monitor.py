# SPDX-License-Identifier: MulanPSL-2.0
import io
import json
import threading
import unittest

import httpx

from monitor import judge, observe, request, window
from score import expected, score


class MonitorTests(unittest.TestCase):
    def test_window_keeps_lift_before_drop(self):
        history = {i: b"jpeg" for i in range(17)}
        self.assertEqual([i for i, _ in window(history, 16)], [10, 12, 14, 16])

    def test_payload_uses_only_timestamps_and_pixels(self):
        payload = request("model", [(2, b"aa"), (4, b"bb")])
        self.assertEqual(payload["state"][::2], ["t=2 seconds", "t=4 seconds"])
        self.assertEqual(payload["state"][1]["image_url"]["url"], "data:image/jpeg;base64,YWE=")
        self.assertEqual(set(payload), {"model", "questions", "state"})

    def test_wire_and_failures(self):
        for status, choice, want in [(200, "drop", "drop"), (200, "uncertain", "uncertain"),
                                     (200, "unexpected", "invalid"), (502, None, "http_502")]:
            def respond(req):
                self.assertEqual(req.url.path, "/alpha/decisions")
                return httpx.Response(status, json={"answers": {"motion": {"type": "choice", "choice": choice}}})
            with httpx.Client(base_url="https://test.invalid/alpha/", transport=httpx.MockTransport(respond)) as c:
                self.assertEqual(judge(c, "test", [(0, b"aa")]), want)

    def test_in_flight_work_never_builds_a_queue(self):
        release = threading.Event()
        seen = []

        def slow(frames):
            seen.append([t for t, _ in frames])
            release.wait(2)
            return "wrong"

        class Log(io.StringIO):
            def write(self, line):
                if '"end"' in line:
                    release.set()
                return super().write(line)

        log = Log()
        observe(((t, b"jpeg") for t in range(21)), slow, log)
        events = list(map(json.loads, log.getvalue().splitlines()))
        self.assertEqual(seen, [[0, 2, 4]])
        self.assertEqual([e["skipped"] for e in events if "skipped" in e], [8, 12, 16])
        self.assertEqual(score("wrong", events)[0][3], "late")

    def test_incomplete_stream_is_an_error(self):
        with self.assertRaises(RuntimeError):
            observe([(0, b"jpeg")], None, io.StringIO())

    def test_alerts_and_abstentions(self):
        for case, choice, want in [("normal", "wrong", "false alarm"), ("drop", "normal", "miss"),
                                   ("drop", "wrong", "wrong cause"), ("drop", "timeout", "error"),
                                   ("occluded", "uncertain", "match"), ("normal", "uncertain", "visibility mismatch")]:
            events = [dict(frames=[12], sent=12, received=13, choice=choice), dict(end=20)]
            self.assertEqual(score(case, events)[0][3], want)
        self.assertEqual(expected("stall", 4), "normal")
        self.assertEqual(expected("stall", 8), "stall")
        self.assertEqual(expected("occluded", 16), "normal")
