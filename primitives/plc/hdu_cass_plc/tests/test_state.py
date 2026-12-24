"""Handler state-tracking regression tests: mocks only, no PLC connection."""
import ast
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hdu_cass_plc import conventions, safety  # noqa: E402

SOURCE = Path(__file__).resolve().parents[1] / "hdu_cass_plc/main.py"


def _load(*names, **namespace):
    tree = ast.parse(SOURCE.read_text())
    fns = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
    extra = [n for n in tree.body if isinstance(n, ast.Assign)
             and any(getattr(t, "id", "") == "PLC_NOT_READY" for t in n.targets)]
    namespace.setdefault("log", Mock())
    namespace.setdefault("_lock", __import__("threading").Lock())
    namespace.setdefault("_state", {"powered": True, "homed": True})
    namespace.setdefault("LINK_LOST_CODES", frozenset({1, 2, 3, 4}))
    namespace.setdefault("_cfg", {"dof": 6, "supports_mcs": True, "reject_zero_target": True})
    namespace.setdefault("_limits", safety.empty())
    namespace.setdefault("conv", conventions)
    namespace.setdefault("safety", safety)
    exec(compile(ast.Module(body=fns + extra, type_ignores=[]), str(SOURCE), "exec"), namespace)
    return namespace


def _res(ok=True, status=0, te=0):
    return SimpleNamespace(transport_ok=ok, plc_status=status, transport_error=te,
                           plc_err=0, plc_busy=0, elapsed_s=0.0)


class TestDof(unittest.TestCase):
    def setUp(self):
        self.fn = _load("_dof")["_dof"]

    def test_valid(self):
        for v in (1, 6, 6.0):
            self.assertEqual(self.fn({"dof": v}), int(v))

    def test_rejected(self):
        for bad in ("6", None, True, 6.5, 0, 7, float("nan"), float("inf")):
            with self.subTest(value=bad), self.assertRaises(ValueError):
                self.fn({"dof": bad})
        with self.assertRaises(ValueError):
            self.fn({})


class TestHandlerStateTracking(unittest.TestCase):
    def _ns(self, name, bridge):
        record, note, note_status = Mock(), Mock(), Mock()
        ns = _load(name, _guard=lambda: True, _target=lambda req: ("plc", 2000),
                   _coord_system=lambda req: int(req.coord_system),
                   _bridge=bridge, _record=record, _note_link=note,
                   _note_plc_status=note_status,
                   time=SimpleNamespace(monotonic=lambda: 1.0), TE_NOT_READY=11)
        return ns, ns[name], record, note_status

    def test_power_handlers_note_plc_status(self):
        for name, method in (("_power_on_fields", "power_on"), ("_power_off_fields", "power_off")):
            with self.subTest(handler=name):
                bridge = Mock()
                ns, fn, record, note_status = self._ns(name, bridge)
                res = _res(ok=True, status=4)
                getattr(bridge, method).return_value = res
                fn(object())
                note_status.assert_called_once_with(4)
                record.assert_not_called()

    def test_move_success_clears_homed(self):
        bridge = Mock()
        ns, fn, record, note_status = self._ns("_move_fields", bridge)
        bridge.move.return_value = _res(ok=True, status=0)
        req = SimpleNamespace(coord_system=1, position=[1.0, 2.0, 3.0])
        fn(req)
        record.assert_called_once_with(homed=False)
        note_status.assert_called_once_with(0)

    def test_move_failure_does_not_touch_state(self):
        bridge = Mock()
        ns, fn, record, note_status = self._ns("_move_fields", bridge)
        bridge.move.return_value = _res(ok=True, status=2)
        req = SimpleNamespace(coord_system=1, position=[1.0, 2.0, 3.0])
        fn(req)
        record.assert_not_called()
        note_status.assert_called_once_with(2)


class TestNotePlcStatus(unittest.TestCase):
    def test_status_four_clears_powered_and_homed(self):
        ns = _load("_note_plc_status")
        state = {"powered": True, "homed": True}
        ns["_state"] = state
        ns["_note_plc_status"](4)
        self.assertEqual(state, {"powered": False, "homed": False})

    def test_other_status_kept(self):
        ns = _load("_note_plc_status")
        state = {"powered": True, "homed": True}
        ns["_state"] = state
        ns["_note_plc_status"](0)
        self.assertEqual(state, {"powered": True, "homed": True})


if __name__ == "__main__":
    unittest.main(verbosity=2)
