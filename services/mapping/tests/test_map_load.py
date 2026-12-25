# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import os
import sqlite3
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import patch

from mapping_rbnx import map_ops


class PartialOptimizedMapTest(unittest.TestCase):
    def _records(self, optimized, linked, unlinked=(), intermediate=()):
        """The optimized record of a saved database and of its runtime copy."""
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        saved = os.path.join(tmp.name, "rtabmap.db")
        ids = struct.pack(f"<{len(optimized)}i", *optimized)
        with sqlite3.connect(saved) as con:
            con.execute("CREATE TABLE Admin (opt_ids BLOB, opt_poses BLOB, opt_map BLOB)")
            con.execute("CREATE TABLE Node (id INTEGER, weight INTEGER)")
            con.execute("CREATE TABLE Link (from_id INTEGER, to_id INTEGER)")
            con.execute("INSERT INTO Admin VALUES (?, ?, ?)",
                        (zlib.compress(ids) + struct.pack("<3i", 1, len(optimized), 4), b"p", b"m"))
            con.executemany("INSERT INTO Node VALUES (?, ?)",
                            [(i, -1 if i in intermediate else 0) for i in (*linked, *unlinked)])
            con.executemany("INSERT INTO Link VALUES (?, ?)",
                            [pair for i, j in zip(linked, linked[1:]) for pair in ((i, j), (j, i))])
        with patch.object(map_ops, "RUNTIME_DB_DIR", os.path.join(tmp.name, "runtime")):
            copy = map_ops._runtime_db_copy(saved, "office")
        record = "SELECT opt_ids IS NULL, opt_poses, opt_map FROM Admin"
        return [sqlite3.connect(path).execute(record).fetchone() for path in (saved, copy)]

    def test_a_record_for_working_memory_only_is_dropped_from_the_runtime_copy(self):
        saved, copy = self._records(optimized=range(1601, 2001), linked=range(1, 2001))
        self.assertEqual(copy, (1, None, None))
        self.assertEqual(saved, (0, b"p", b"m"))

    def test_a_record_for_the_whole_graph_is_kept(self):
        # Landmark ids are negative; unlinked and intermediate nodes are not part of the record.
        _, copy = self._records(optimized=[-2, -1, *range(1, 100)], linked=range(1, 101),
                                unlinked=range(200, 230), intermediate=[100])
        self.assertEqual(copy, (0, b"p", b"m"))

    def test_landmark_ids_do_not_stand_in_for_missing_nodes(self):
        _, copy = self._records(optimized=[*range(-20, 0), *range(1, 81)], linked=range(1, 101))
        self.assertEqual(copy, (1, None, None))


def _ros_stubs():
    msg = types.ModuleType("rcl_interfaces.msg")
    msg.Parameter, msg.ParameterValue = SimpleNamespace, SimpleNamespace
    msg.ParameterType = SimpleNamespace(PARAMETER_STRING=4)
    srv = types.ModuleType("rcl_interfaces.srv")
    srv.GetParameters = SimpleNamespace(Request=SimpleNamespace)
    srv.SetParameters = SimpleNamespace(Request=SimpleNamespace)
    std = types.ModuleType("std_srvs.srv")
    std.Empty = SimpleNamespace(Request=SimpleNamespace)
    return {"rcl_interfaces": types.ModuleType("rcl_interfaces"), "rcl_interfaces.msg": msg,
            "rcl_interfaces.srv": srv, "std_srvs": types.ModuleType("std_srvs"), "std_srvs.srv": std}


class ModeSwitchTest(unittest.TestCase):
    def _engine(self, refuse=False, **launched):
        """A fake RTAB-Map parameter server; returns (its parameters, the calls it received)."""
        params = {"Rtabmap/MemoryThr": "400", "Rtabmap/TimeThr": "0", "Mem/InitWMWithAllNodes": "false", **launched}
        calls = []

        def call(_node, _srv, name, request, timeout_s=5.0):
            name = name.rsplit("/", 1)[1]
            calls.append(name)
            if name == "get_parameters":
                return True, SimpleNamespace(values=[SimpleNamespace(string_value=params[n]) for n in request.names])
            if name == "set_parameters":
                if not refuse:
                    params.update({p.name: p.value.string_value for p in request.parameters})
                return True, SimpleNamespace(results=[SimpleNamespace(successful=not refuse, reason="read-only")
                                                      for _ in request.parameters])
            return True, None

        for context in (patch.dict(sys.modules, _ros_stubs()), patch.object(map_ops, "_call_service", call),
                        patch.object(map_ops, "_mapping_memory_cap", None)):
            context.start()
            self.addCleanup(context.stop)
        return params, calls

    def test_a_load_lifts_the_cap_and_mapping_restores_it(self):
        params, calls = self._engine()
        self.assertEqual(map_ops._apply_memory_params(object(), "localization", 5.0), (True, ""))
        self.assertEqual(params, {"Rtabmap/MemoryThr": "0", "Rtabmap/TimeThr": "0", "Mem/InitWMWithAllNodes": "true"})
        self.assertEqual(map_ops._set_mode(object(), "mapping"), (True, "set_mode_mapping"))
        self.assertEqual(params, {"Rtabmap/MemoryThr": "400", "Rtabmap/TimeThr": "0", "Mem/InitWMWithAllNodes": "false"})
        self.assertEqual(calls, ["get_parameters", "set_parameters", "update_parameters",
                                 "get_parameters", "set_parameters", "update_parameters",
                                 "set_mode_mapping", "update_parameters"])

    def test_the_cap_restored_is_the_one_the_engine_was_mapping_with(self):
        params, _ = self._engine()
        map_ops._apply_memory_params(object(), "localization", 5.0)
        map_ops._apply_memory_params(object(), "localization", 5.0)  # a second load: still 400
        map_ops._set_mode(object(), "mapping")
        self.assertEqual(params["Rtabmap/MemoryThr"], "400")
        params["Rtabmap/MemoryThr"] = "150"  # the engine was relaunched with another profile
        map_ops._set_mode(object(), "mapping")  # nothing lifted: its cap is left alone
        self.assertEqual(params["Rtabmap/MemoryThr"], "150")
        map_ops._apply_memory_params(object(), "localization", 5.0)
        # Relaunched again while the cap was lifted: the new engine keeps its own cap.
        params.update({"Rtabmap/MemoryThr": "80", "Mem/InitWMWithAllNodes": "false"})
        map_ops._set_mode(object(), "mapping")
        self.assertEqual(params["Rtabmap/MemoryThr"], "80")

    def test_switching_in_place_leaves_the_memory_parameters_alone(self):
        params, calls = self._engine()
        self.assertEqual(map_ops._set_mode(object(), "localization"), (True, "set_mode_localization"))
        self.assertEqual(map_ops._set_mode(object(), "mapping"), (True, "set_mode_mapping"))
        self.assertEqual(params["Rtabmap/MemoryThr"], "400")
        self.assertEqual(calls, ["set_mode_localization", "update_parameters",
                                 "get_parameters", "set_mode_mapping", "update_parameters"])

    def test_a_refused_parameter_is_reported(self):
        self._engine(refuse=True)
        ok, detail = map_ops._apply_memory_params(object(), "localization", 5.0)
        self.assertFalse(ok)
        self.assertIn("read-only", detail)

    def test_the_switch_is_reported_when_only_the_parameter_sync_after_it_fails(self):
        def call(_node, _srv, name, _request, timeout_s=5.0):
            return not name.endswith("update_parameters"), "timed out"

        with (patch.dict(sys.modules, _ros_stubs()), patch.object(map_ops, "_call_service", call),
              self.assertLogs(map_ops.log, "ERROR")):
            ok, detail = map_ops._set_mode(object(), "localization")
        self.assertTrue(ok)
        self.assertIn("update_parameters failed", detail)


class CommandLockTest(unittest.TestCase):
    def test_rtabmap_commands_run_one_at_a_time(self):
        running, most = [], []

        @map_ops._rtabmap_command
        def command():
            running.append(1)
            most.append(len(running))
            time.sleep(0.02)
            running.pop()

        with patch.object(map_ops, "active_algo", return_value="rtabmap"):
            threads = [threading.Thread(target=command) for _ in range(4)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
        self.assertEqual(most, [1, 1, 1, 1])


class RuntimeCopyCleanupTest(unittest.TestCase):
    def test_a_copy_that_fails_its_check_is_removed(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        saved = os.path.join(tmp.name, "rtabmap.db")
        open(saved, "wb").close()
        runtime = os.path.join(tmp.name, "runtime")
        with (patch.object(map_ops, "RUNTIME_DB_DIR", runtime),
              patch.object(map_ops, "_sqlite_quick_check", return_value=(False, "malformed")),
              self.assertRaisesRegex(RuntimeError, "malformed")):
            map_ops._runtime_db_copy(saved, "office")
        self.assertEqual(os.listdir(runtime), [])

    def test_two_copies_in_the_same_millisecond_are_two_files(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        saved = os.path.join(tmp.name, "rtabmap.db")
        open(saved, "wb").close()
        with (patch.object(map_ops, "RUNTIME_DB_DIR", os.path.join(tmp.name, "runtime")),
              patch.object(map_ops, "_sqlite_quick_check", return_value=(True, "ok")),
              patch.object(map_ops.time, "time", return_value=1700000000.0)):
            first = map_ops._runtime_db_copy(saved, "office")
            second = map_ops._runtime_db_copy(saved, "office")
        self.assertNotEqual(first, second)
        self.assertTrue(os.path.isfile(first) and os.path.isfile(second))

    def test_an_acknowledged_swap_leaves_only_the_new_copy_of_that_map(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        names = ["office-1.db", "office-1.db.back", "office-2.db", "office-3.db",
                 "office-annex-1.db", "lab-1.db"]
        for name in names:
            open(os.path.join(tmp.name, name), "wb").close()
        with patch.object(map_ops, "RUNTIME_DB_DIR", tmp.name):
            map_ops._remove_old_runtime_copies("office", keep=os.path.join(tmp.name, "office-3.db"))
        self.assertEqual(sorted(os.listdir(tmp.name)), ["lab-1.db", "office-3.db", "office-annex-1.db"])


class LoadMapTransactionTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        map_dir = os.path.join(self.tmp.name, "target")
        os.makedirs(map_dir)
        self.saved_db = os.path.join(map_dir, "rtabmap.db")
        open(self.saved_db, "wb").close()

    def test_localization_precedes_database_load_and_publish_is_verified(self):
        order = []
        barrier = {"subscription": object()}

        with (
            patch.object(map_ops, "MAPS_DIR", self.tmp.name),
            patch.object(map_ops, "_sqlite_quick_check", return_value=(True, "ok")),
            patch.object(map_ops, "_get_node", return_value=object()),
            patch.object(
                map_ops,
                "_runtime_db_copy",
                side_effect=lambda *_: order.append("copy") or "/runtime/target.db",
            ),
            patch.object(
                map_ops, "_set_mode", side_effect=lambda *_: order.append("mode") or (True, "ok")
            ),
            patch.object(
                map_ops, "_apply_memory_params", side_effect=lambda *_: order.append("memory") or (True, "")
            ),
            patch.object(map_ops.lifecycle, "set_mode",
                         side_effect=lambda *_a, **_k: None),
            patch.object(
                map_ops,
                "_load_database",
                side_effect=lambda *_: order.append("load") or (True, "ok"),
            ),
            patch.object(
                map_ops, "_remove_old_runtime_copies", side_effect=lambda *_a, **_k: order.append("cleanup")
            ),
            patch.object(
                map_ops,
                "_publish_full_map",
                side_effect=lambda *_args, **_kwargs: order.append("publish")
                or (True, "published optimized global map"),
            ),
            patch.object(
                map_ops,
                "_begin_target_map_wait",
                side_effect=lambda *_: order.append("subscribe") or barrier,
            ),
            patch.object(
                map_ops,
                "_finish_target_map_wait",
                side_effect=lambda *_: order.append("verify")
                or (True, "verified fresh occupancy"),
            ),
            patch.object(
                map_ops.lifecycle,
                "set_state",
                side_effect=lambda *_args, **_kwargs: order.append("identity"),
            ),
        ):
            result = map_ops.load_map_impl("target")

        self.assertTrue(result["ok"], result)
        self.assertEqual(
            order,
            # The cap is lifted after the switch: the database open before it is about to be
            # replaced and must not be reloaded with every node first. Earlier copies go only
            # once RTAB-Map has opened the new one.
            ["copy", "mode", "memory", "load", "cleanup", "identity", "publish", "subscribe", "verify"],
        )
        self.assertIn("verified fresh occupancy", result["detail"])

    def test_mode_switch_failure_never_loads_database(self):
        unopened = os.path.join(self.tmp.name, "target-1.db")
        earlier = os.path.join(self.tmp.name, "target-0.db")
        for path in (unopened, earlier):
            open(path, "wb").close()
        with (
            patch.object(map_ops, "MAPS_DIR", self.tmp.name),
            patch.object(map_ops, "RUNTIME_DB_DIR", self.tmp.name),
            patch.object(map_ops, "_sqlite_quick_check", return_value=(True, "ok")),
            patch.object(map_ops, "_get_node", return_value=object()),
            patch.object(map_ops, "_runtime_db_copy", return_value=unopened),
            patch.object(map_ops, "_set_mode", return_value=(False, "mode failed")),
            patch.object(map_ops, "_load_database") as load,
        ):
            result = map_ops.load_map_impl("target")

        self.assertFalse(result["ok"])
        self.assertIn("before load", result["detail"])
        load.assert_not_called()
        # The copy RTAB-Map was never asked to open goes; one it may still have open stays.
        self.assertFalse(os.path.exists(unopened))
        self.assertTrue(os.path.exists(earlier))

    def test_a_refused_memory_parameter_removes_the_unopened_copy(self):
        unopened = os.path.join(self.tmp.name, "target-1.db")
        open(unopened, "wb").close()
        with (
            patch.object(map_ops, "MAPS_DIR", self.tmp.name),
            patch.object(map_ops, "RUNTIME_DB_DIR", self.tmp.name),
            patch.object(map_ops, "_sqlite_quick_check", return_value=(True, "ok")),
            patch.object(map_ops, "_get_node", return_value=object()),
            patch.object(map_ops, "_runtime_db_copy", return_value=unopened),
            patch.object(map_ops, "_set_mode", return_value=(True, "ok")),
            patch.object(map_ops.lifecycle, "set_mode"),
            patch.object(map_ops, "_apply_memory_params", return_value=(False, "rtabmap refused Rtabmap/MemoryThr")),
            patch.object(map_ops, "_load_database") as load,
        ):
            result = map_ops.load_map_impl("target")
        self.assertFalse(result["ok"])
        load.assert_not_called()
        self.assertFalse(os.path.exists(unopened))

    @staticmethod
    def _occupancy(width, height, resolution, data):
        return SimpleNamespace(
            info=SimpleNamespace(
                width=width,
                height=height,
                resolution=resolution,
                origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)),
            ),
            data=data,
        )

    def test_occupancy_readiness_accepts_optimized_non_empty_map(self):
        msg = self._occupancy(3, 2, 0.05, [-1, 0, 0, 100, -1, 0])

        ready, summary = map_ops._occupancy_sample_ready(msg)

        self.assertTrue(ready)
        self.assertIn("3x2@0.050000", summary)
        self.assertIn("known=4", summary)

    def test_occupancy_readiness_rejects_unknown_or_malformed_grid(self):
        unknown = self._occupancy(3, 2, 0.05, [-1] * 6)
        malformed = self._occupancy(3, 2, 0.05, [0] * 5)
        no_resolution = self._occupancy(3, 2, 0.0, [0] * 6)

        self.assertFalse(map_ops._occupancy_sample_ready(unknown)[0])
        self.assertFalse(map_ops._occupancy_sample_ready(malformed)[0])
        self.assertFalse(map_ops._occupancy_sample_ready(no_resolution)[0])


if __name__ == "__main__":
    unittest.main()
