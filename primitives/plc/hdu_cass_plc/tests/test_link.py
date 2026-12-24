"""会话管理（link.py）的纯逻辑单测：不需要 PLC、不需要 robonix 运行时。

这里钉住四件事，都是「错了会在现场表现为诡异故障」的：
1. 白名单在**发 SYN 之前**判（te=6），不在白名单的目标一个字节都不发；
2. 目标地址非法（请求没填、配置也没有）报 te=7，不是去连 ""；
3. 传输参数表外的键必须报错（拼错的键静默忽略是最坏的静默失败）；
4. poisoned 的目标之后一律 te=1，不做自动重连。

真正的收发、超时、握手在 plc_sdk 里，属于标准件；这里只测包在它外面的策略。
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
        # io_timeout 少一个 s：静默忽略等于「用默认值」，现场不会发现。
        with self.assertRaises(ValueError) as ctx:
            link.transport_config({"io_timeout": 3})
        self.assertIn("不认识", str(ctx.exception))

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
        # POWER_ON 要等 PLC 内部完成，用普通往返超时打必然误判。
        with self.assertRaises(ValueError):
            link.transport_config({"io_timeout_s": 10.0, "power_timeout_s": 3.0})

    def test_semantic_keys_ignored(self):
        # 清单里的语义字段交给 main.py，不属于传输层。
        out = link.transport_config(
            {"dof": 6}, ignored=link.SEMANTIC_KEYS
        )
        self.assertNotIn("dof", out)

    def test_workcell_file_ignored(self):
        # 部署字段不该让传输层报错。
        out = link.transport_config({"workcell_file": "config/workcell.yaml"})
        self.assertNotIn("workcell_file", out)

    def test_shutdown_power_off_is_semantic(self):
        # 关栈下电由 main.py 解释。它必须列在 SEMANTIC_KEYS 里，否则
        # transport_config 会把它当未知键、INIT 直接失败。
        self.assertIn("shutdown_power_off", link.SEMANTIC_KEYS)
        out = link.transport_config(
            {"shutdown_power_off": False}, ignored=link.SEMANTIC_KEYS
        )
        self.assertNotIn("shutdown_power_off", out)


class TestReply(unittest.TestCase):
    def test_failure_shape(self):
        r = link.Reply.failure(6, "不在白名单")
        self.assertFalse(r.transport_ok)
        self.assertEqual(r.transport_error, 6)
        self.assertEqual(r.plc_status, -1)    # PLC 根本没说话
        self.assertIn("白名单", r.detail)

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
    """白名单 / 地址校验发生在建连之前 —— 这三条不碰网络。"""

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
        # 显式 [] = 不限制；但地址本身仍要合法。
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
            self.assertIn("断电复位", str(ctx.exception))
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
        # 关栈下电只对「真的连着、通道没坏」的目标发帧：不凭空建连（PLC 已断电
        # 时会卡在握手超时），也不在 poisoned 通道上发（session() 本来就拒绝）。
        class FakeClient:
            connected = True

        pool = link.TargetPool(allowed_hosts=("10.0.0.1",))
        try:
            self.assertEqual(pool.targets(), [])

            # 只有 _Target 被建出来、却从没连上：不算。
            pool.poison("10.0.0.1", 2000, "seeded")
            self.assertEqual(pool.targets(), [])

            # 连上且没 poisoned：算。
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
        # 本工程固件 ARM1_tsCoordType = 1；发 3 维会被回 status=1。
        self.assertEqual(link.COORD_TYPE, 1)

    def test_channel_lost_excludes_non_link_codes(self):
        # 忙 / 白名单 / 参数错说明链路是好的，不能因此判定通道失效。
        for good in (5, 6, 7):
            self.assertNotIn(good, link._CHANNEL_LOST)
        for bad in (1, 2, 3, 4):
            self.assertIn(bad, link._CHANNEL_LOST)


if __name__ == "__main__":
    unittest.main(verbosity=2)
