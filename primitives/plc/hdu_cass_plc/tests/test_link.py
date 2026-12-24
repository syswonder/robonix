"""Pure-logic unit tests for session management (link.py): no PLC, no robonix runtime needed.

These pin down four things, all of which "would show up as weird field failures
if wrong":
1. The whitelist is checked **before sending SYN** (te=6); not a single byte is
   sent to a target not in the whitelist;
2. An invalid target address (not given in request, not in config either) gives
   te=7 rather than trying to connect to "";
3. Keys outside the transport parameter table must raise (silently ignoring a
   typo'd key is the worst kind of silent failure);
4. A poisoned target always returns te=1 afterwards, with no auto-reconnect.

Actual send/receive, timeouts, and handshakes live in plc_sdk and are a standard
component; here we only test the policy wrapping it.
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from hdu_cass_plc import link  # noqa: E402


class TestTransportConfig(unittest.TestCase):
    def test_defaults(self):
        out = link.transport_config({})
        self.assertEqual(out["io_timeout_s"], 3.0)
        self.assertEqual(out["max_queue_depth"], 8)
        self.assertIsInstance(out["max_queue_depth"], int)

    def test_values_coerced(self):
        out = link.transport_config({"io_timeout_s": "5", "max_queue_depth": "4"})
        self.assertEqual(out["io_timeout_s"], 5.0)
        self.assertEqual(out["max_queue_depth"], 4)

    def test_unknown_key_rejected(self):
        # io_timeout is missing the trailing s: silently ignoring it equals "use the default", which would go unnoticed in the field.
        with self.assertRaises(ValueError) as ctx:
            link.transport_config({"io_timeout": 3})
        self.assertIn("unknown", str(ctx.exception))

    def test_negative_rejected(self):
        with self.assertRaises(ValueError):
            link.transport_config({"io_timeout_s": -1})

    def test_non_finite_rejected(self):
        with self.assertRaises(ValueError):
            link.transport_config({"io_timeout_s": float("nan")})

    def test_queue_depth_must_be_positive(self):
        with self.assertRaises(ValueError):
            link.transport_config({"max_queue_depth": 0})

    def test_power_shorter_than_io_rejected(self):
        # POWER_ON waits for the PLC to finish internally; using a normal round-trip timeout will certainly misjudge.
        with self.assertRaises(ValueError):
            link.transport_config({"io_timeout_s": 10.0, "power_timeout_s": 3.0})

    def test_semantic_keys_ignored(self):
        # Semantic fields in the manifest go to main.py, not the transport layer.
        out = link.transport_config(
            {"dof": 6}, ignored=link.SEMANTIC_KEYS
        )
        self.assertNotIn("dof", out)

    def test_workcell_file_ignored(self):
        # Deployment fields should not make the transport layer raise.
        out = link.transport_config({"workcell_file": "config/workcell.yaml"})
        self.assertNotIn("workcell_file", out)

    def test_shutdown_power_off_is_semantic(self):
        # Shutdown power-off is interpreted by main.py. It must be listed in
        # SEMANTIC_KEYS, otherwise transport_config would treat it as an unknown
        # key and INIT would fail immediately.
        self.assertIn("shutdown_power_off", link.SEMANTIC_KEYS)
        out = link.transport_config(
            {"shutdown_power_off": False}, ignored=link.SEMANTIC_KEYS
        )
        self.assertNotIn("shutdown_power_off", out)


class TestReply(unittest.TestCase):
    def test_failure_shape(self):
        r = link.Reply.failure(6, "not in whitelist")
        self.assertFalse(r.transport_ok)
        self.assertEqual(r.transport_error, 6)
        self.assertEqual(r.plc_status, -1)    # the PLC never spoke
        self.assertIn("whitelist", r.detail)

    def test_from_client_link_failure(self):
        class FakeResult:
            transport_ok = False
            transport_error = 3
            status = -1
            err = 0
            busy = 0
            values = ()
            elapsed = 1.5

        r = link.Reply.from_client(FakeResult())
        self.assertFalse(r.transport_ok)
        self.assertEqual(r.transport_error, 3)
        self.assertEqual(r.plc_status, -1)

    def test_from_client_ok(self):
        class FakeResult:
            transport_ok = True
            transport_error = 0
            status = 0
            err = 0
            busy = 0
            values = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
            elapsed = 0.2

        r = link.Reply.from_client(FakeResult())
        self.assertTrue(r.ok)
        self.assertEqual(r.values, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0))


class TestPoolGuard(unittest.TestCase):
    """Whitelist / address validation happens before connecting -- these three do not touch the network."""

    def setUp(self):
        self.pool = link.TargetPool(allowed_hosts=("192.168.0.104",))

    def tearDown(self):
        self.pool.close()

    def test_empty_target_rejected(self):
        with self.assertRaises(link.PoolError) as ctx:
            with self.pool.session("", 0):
                pass
        self.assertEqual(ctx.exception.transport_error, link.TE_BAD_ARG)

    def test_bad_port_rejected(self):
        with self.assertRaises(link.PoolError) as ctx:
            with self.pool.session("192.168.0.104", 70000):
                pass
        self.assertEqual(ctx.exception.transport_error, link.TE_BAD_ARG)

    def test_forbidden_target_rejected(self):
        with self.assertRaises(link.PoolError) as ctx:
            with self.pool.session("10.0.0.9", 2000):
                pass
        self.assertEqual(ctx.exception.transport_error, link.TE_FORBIDDEN)

    def test_empty_whitelist_means_unrestricted(self):
        # Explicit [] = unrestricted; but the address itself must still be valid.
        pool = link.TargetPool(allowed_hosts=())
        try:
            with self.assertRaises(link.PoolError) as ctx:
                with pool.session("", 0):
                    pass
            self.assertEqual(ctx.exception.transport_error, link.TE_BAD_ARG)
        finally:
            pool.close()


class TestPoison(unittest.TestCase):
    def test_poisoned_target_refuses_without_connecting(self):
        pool = link.TargetPool(allowed_hosts=("10.0.0.1",))
        try:
            pool.poison("10.0.0.1", 2000, "transport_error=3")
            with self.assertRaises(link.PoolError) as ctx:
                with pool.session("10.0.0.1", 2000):
                    pass
            self.assertEqual(ctx.exception.transport_error, link.TE_LINK)
            self.assertIn("power-cycle", str(ctx.exception))
        finally:
            pool.close()

    def test_poison_is_idempotent(self):
        pool = link.TargetPool(allowed_hosts=("10.0.0.1",))
        try:
            pool.poison("10.0.0.1", 2000, "first")
            pool.poison("10.0.0.1", 2000, "second")
            self.assertEqual(pool.stats()["10.0.0.1:2000"]["poisoned"], "first")
        finally:
            pool.close()

    def test_targets_only_connected_and_healthy(self):
        # Shutdown power-off only sends frames to targets "really connected
        # with a healthy channel": no ad-hoc connections (when the PLC is
        # already powered off, it would hang in the handshake timeout), and no
        # frames on poisoned channels (session() already rejects them).
        class FakeClient:
            connected = True

        pool = link.TargetPool(allowed_hosts=("10.0.0.1",))
        try:
            self.assertEqual(pool.targets(), [])

            # Only a _Target exists but was never connected: not counted.
            pool.poison("10.0.0.1", 2000, "seeded")
            self.assertEqual(pool.targets(), [])

            # Connected and not poisoned: counted.
            pool._target_for("10.0.0.2", 2000).client = FakeClient()
            self.assertEqual(pool.targets(), [("10.0.0.2", 2000)])
        finally:
            pool.close()

    def test_poison_closes_and_drops_existing_client(self):
        class FakeClient:
            connected = True

            def __init__(self):
                self.closed = False

            def close_session(self, quiet=False):
                return True

            def close(self):
                self.closed = True

        pool = link.TargetPool(allowed_hosts=("10.0.0.1",))
        try:
            fake = FakeClient()
            target = pool._target_for("10.0.0.1", 2000)
            target.client = fake
            self.assertTrue(pool.stats()["10.0.0.1:2000"]["connected"])
            pool.poison("10.0.0.1", 2000, "transport_error=3")
            self.assertTrue(fake.closed)
            self.assertFalse(pool.stats()["10.0.0.1:2000"]["connected"])
        finally:
            pool.close()


class TestConstants(unittest.TestCase):
    def test_coord_type_is_six_dimensional(self):
        # This project's firmware ARM1_tsCoordType = 1; sending 3 dimensions gets status=1 back.
        self.assertEqual(link.COORD_TYPE, 1)

    def test_channel_lost_excludes_non_link_codes(self):
        # Busy / whitelist / bad-arg mean the link is healthy and must not be judged channel-lost.
        for good in (5, 6, 7):
            self.assertNotIn(good, link._CHANNEL_LOST)
        for bad in (1, 2, 3, 4):
            self.assertIn(bad, link._CHANNEL_LOST)


if __name__ == "__main__":
    unittest.main(verbosity=2)
