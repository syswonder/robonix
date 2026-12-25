#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Unit tests for the bridge zenoh helper scripts.

Covers the behaviour that breaks silently on a ROS template update:
first-occurrence pinning against a template-shaped fixture, the drift
assertion's exit, the iface resolver's endpoint parsing, and the router
readiness probe's exit codes.
"""

import importlib.util
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import textwrap
import unittest

SIM_ROOT = Path(__file__).resolve().parents[1]
BRIDGE_ROOT = SIM_ROOT / "bridge"


def load_helper(name: str):
    """Load a bridge helper module by file path, without package imports."""
    spec = importlib.util.spec_from_file_location(name, BRIDGE_ROOT / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Template-shaped fixture: the structural facts pinning relies on — top-level
# mode, multi-line listen endpoints, and scouting.multicast owning the FIRST
# `enabled: false` and the only `interface: "auto"` — plus one later
# `enabled: false` that must survive pinning.
SESSION_TEMPLATE = textwrap.dedent("""\
    {
      mode: "peer",
      connect: {
        endpoints: [
          "tcp/localhost:7447"
        ],
      },
      listen: {
        endpoints: [
          "tcp/localhost:0"
        ],
      },
      scouting: {
        multicast: {
          enabled: false,
          address: "224.0.0.224:7446",
          interface: "auto",
        },
      },
      plugins: {
        storage: {
          enabled: false,
        },
      },
    }
    """)

ROUTER_TEMPLATE = textwrap.dedent("""\
    {
      listen: {
        endpoints: [
          "tcp/[::]:7447"
        ],
      },
      scouting: {
        multicast: {
          enabled: false,
          interface: "auto",
        },
      },
    }
    """)


class ZenohPinConfigTest(unittest.TestCase):
    """First-occurrence pinning and the drift assertion, on temp copies."""

    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.pin = load_helper("zenoh_pin_config")
        self.session_path = Path(self.temp.name) / "session.json5"
        self.router_path = Path(self.temp.name) / "router.json5"
        self.pin.SESSION_CONFIG = str(self.session_path)
        self.pin.ROUTER_CONFIG = str(self.router_path)

    def test_session_pin_replaces_mode_endpoints_and_scouting(self) -> None:
        self.session_path.write_text(SESSION_TEMPLATE)
        self.pin.pin_session("tcp/192.168.7.1:7447", "client", "enp5")
        out = self.session_path.read_text()
        self.assertIn('mode: "client",', out)
        self.assertIn('endpoints: ["tcp/192.168.7.1:7447"]', out)
        self.assertIn('interface: "enp5"', out)
        # scouting flipped; the later plugins flag untouched
        self.assertEqual(out.count("enabled: true,"), 1)
        self.assertEqual(out.count("enabled: false,"), 1)

    def test_router_pin_flips_scouting_and_keeps_listen(self) -> None:
        self.router_path.write_text(ROUTER_TEMPLATE)
        self.pin.pin_router("enp5")
        out = self.router_path.read_text()
        self.assertIn('interface: "enp5"', out)
        self.assertIn("enabled: true,", out)
        self.assertIn("tcp/[::]:7447", out)

    def test_drift_fails_loudly(self) -> None:
        drifted = SESSION_TEMPLATE.replace("enabled: false,", "")
        self.session_path.write_text(drifted)
        with self.assertRaises(SystemExit) as ctx:
            self.pin.pin_session("tcp/192.168.7.1:7447", "client", "enp5")
        self.assertIn("template drift", str(ctx.exception))

    def test_missing_file_fails_loudly(self) -> None:
        with self.assertRaises(SystemExit) as ctx:
            self.pin.pin_router("enp5")
        self.assertIn("cannot read", str(ctx.exception))


class ZenohScoutingIfaceTest(unittest.TestCase):
    """Endpoint parsing and exit codes of the iface resolver."""

    def run_iface(self, *args: str) -> subprocess.CompletedProcess:
        script = BRIDGE_ROOT / "zenoh_scouting_iface.py"
        return subprocess.run([sys.executable, str(script), *args],
                              capture_output=True, text=True)

    def test_loopback_resolves_to_lo(self) -> None:
        proc = self.run_iface("tcp/127.0.0.1:7447")
        self.assertEqual(proc.returncode, 0)
        self.assertEqual(proc.stdout.strip(), "lo")

    def test_unowned_address_exits_one(self) -> None:
        proc = self.run_iface("tcp/203.0.113.9:7447")
        self.assertEqual(proc.returncode, 1)
        self.assertIn("no interface owns", proc.stderr)

    def test_unparseable_endpoint_exits_two(self) -> None:
        self.assertEqual(self.run_iface("tcp/not-an-ip:7447").returncode, 2)
        self.assertEqual(self.run_iface().returncode, 2)


class ZenohRouterReadyTest(unittest.TestCase):
    """Exit codes of the router readiness probe."""

    def run_probe(self, port: int) -> subprocess.CompletedProcess:
        script = BRIDGE_ROOT / "zenoh_router_ready.py"
        return subprocess.run([sys.executable, str(script), str(port)],
                              capture_output=True, text=True)

    def test_listening_port_exits_zero(self) -> None:
        listener = socket.socket()
        self.addCleanup(listener.close)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        self.assertEqual(self.run_probe(listener.getsockname()[1]).returncode, 0)

    def test_closed_port_exits_one(self) -> None:
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
        listener.close()  # closed before the probe runs
        self.assertEqual(self.run_probe(port).returncode, 1)


if __name__ == "__main__":
    unittest.main()
