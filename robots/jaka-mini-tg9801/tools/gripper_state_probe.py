#!/usr/bin/env python3
"""Continuously sample TG-9801 gripper state; Space toggles grip / open.

Space: the first press sends grip (close the gripper), the next sends open, and so on.
q / Esc / Ctrl+C: quit.
Sampling is read-only by default; commands go to gripper/grip or gripper/open only when Space is pressed.

When Robonix is not running it falls back to a direct JAKA controller connection
(jkrc + TG-9801 RS485); --direct also forces direct mode. Direct mode takes about
2-3 seconds per sample (reads RS485 registers one by one).

Run from the deployment virtual environment in an interactive terminal:
  .venv/bin/python tools/gripper_state_probe.py
  .venv/bin/python tools/gripper_state_probe.py --direct
  .venv/bin/python tools/gripper_state_probe.py --interval 0.2 --csv /tmp/gripper.csv
"""
from __future__ import annotations

import argparse
import asyncio
import csv
from datetime import datetime, timedelta
import glob
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import termios
import threading
import time
import tty

ROOT = Path(__file__).resolve().parents[1]
# The JAKA arm/gripper primitives live in the main Robonix repo
# (primitives/arm/jaka_mini, primitives/gripper/tg9801), whose root is
# ${ROBONIX_SOURCE_PATH}; fall back to this checkout's repo root.
SOURCE_ROOT = Path(os.environ.get("ROBONIX_SOURCE_PATH") or ROOT.parents[1])
PROTO_DIR = (
    ROOT / "rbnx-boot/cache/skill-pick-rbnx/rbnx-build/codegen/proto_gen"
)

GRASP_LABELS = {
    0: "UNKNOWN",
    1: "NOT_HOLDING",
    2: "HOLDING(firm grip)",
    3: "SLIPPING(slipping)",
}
RAW_STATE_LABELS = {
    0: "normal state",
    1: "motion state",
    2: "firm-grasp state",
    3: "slip-detection state (anti-slip)",
}
MOTION_LABELS = {0: "UNKNOWN", 1: "MOVING", 2: "STOPPED"}
GRIPPER_STROKE_M = 0.098


def label(table, value):
    return table.get(value, "UNKNOWN(%s)" % value)


def load_manifest_jaka_config():
    ip, force, speed = "10.5.5.100", 20, 1100
    try:
        import yaml

        manifest_path = ROOT / "robonix_manifest.yaml"
        manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
        for item in manifest.get("primitive", []):
            config = item.get("config") or {}
            if item.get("name") == "jaka_arm":
                ip = str(config.get("ip", ip))
            elif item.get("name") == "jaka_gripper":
                force = int(config.get("gripper_force", force))
                speed = int(config.get("gripper_speed", speed))
    except Exception:  # noqa: BLE001 - fall back to defaults when config reading fails
        pass
    return ip, force, speed


def _locate_package(configured, source_relative, probe, label):
    candidates = []
    if configured:
        candidates.append(Path(configured))
    candidates.append(SOURCE_ROOT / source_relative)
    candidates.extend(
        Path(path) for path in sorted(glob.glob(str(ROOT / "rbnx-boot/cache/*")))
    )
    for candidate in candidates:
        if (candidate / probe).is_file():
            return candidate
    raise SystemExit(
        f"cannot find {label} (needs {probe}); "
        f"tried: {'; '.join(str(item) for item in candidates)}; "
        "make sure the main repo contains the corresponding primitive "
        "(or set ROBONIX_SOURCE_PATH), run bash build.sh / rbnx boot to "
        "populate rbnx-boot/cache/, or set the package paths in "
        "tools/calibration/config.yaml"
    )


def locate_packages():
    arm_configured = gripper_configured = ""
    try:
        import yaml

        calib = yaml.safe_load(
            (ROOT / "tools/calibration/config.yaml").read_text(encoding="utf-8")
        )
        arm_configured = str(calib.get("jaka_arm_package_path") or "").strip()
        gripper_configured = str(
            calib.get("jaka_gripper_package_path") or ""
        ).strip()
    except Exception:  # noqa: BLE001
        pass
    arm = _locate_package(
        arm_configured,
        "primitives/arm/jaka_mini",
        "jaka_arm/rs485.py",
        "jaka_arm arm package",
    )
    gripper = _locate_package(
        gripper_configured,
        "primitives/gripper/tg9801",
        "jaka_gripper/gripper.py",
        "jaka_gripper gripper package",
    )
    return arm, gripper


def discover(provider_id):
    try:
        raw = subprocess.check_output(
            ["rbnx", "inspect"],
            text=True,
            timeout=5,
            stderr=subprocess.DEVNULL,
        )
    except Exception as exc:
        raise RuntimeError("rbnx inspect failed (is Atlas running?)") from exc
    data = json.loads(raw)
    providers = data.get("providers", {})
    provider = providers.get(provider_id)
    if not provider:
        raise RuntimeError(f"no provider {provider_id!r}")

    grpc_endpoint = None
    grpc_method = None
    mcp_endpoints = {}
    wanted_mcp = {
        "robonix/primitive/gripper/grip": "grip",
        "robonix/primitive/gripper/open": "open",
    }
    for endpoint in provider.get("endpoints", []):
        contract = endpoint.get("contract_id", "")
        transport = endpoint.get("transport", "")
        if (
            contract == "robonix/primitive/gripper/get_state"
            and transport == "TRANSPORT_GRPC"
        ):
            params = endpoint.get("params", {})
            grpc_endpoint = endpoint["endpoint"]
            grpc_method = params.get("method")
        if contract in wanted_mcp and transport == "TRANSPORT_MCP":
            mcp_endpoints[wanted_mcp[contract]] = endpoint["endpoint"]
    if not grpc_endpoint or not grpc_method:
        raise RuntimeError("cannot find a gRPC endpoint for gripper/get_state")
    return (grpc_endpoint, grpc_method), mcp_endpoints


def mcp_call(url, tool, arguments):
    from mcp import ClientSession
    from mcp.client.streamable_http import streamablehttp_client

    async def run():
        timeout = timedelta(seconds=75)
        async with streamablehttp_client(
            url, timeout=timeout, sse_read_timeout=timeout
        ) as (read, write, _):
            async with ClientSession(
                read, write, read_timeout_seconds=timeout
            ) as session:
                await session.initialize()
                reply = await session.call_tool(tool, arguments)
        if reply.isError:
            raise RuntimeError(f"{tool}: MCP call returned an error")
        response = reply.structuredContent
        if response is None:
            text = "".join(
                item.text for item in reply.content if hasattr(item, "text")
            )
            response = json.loads(text) if text else {}
        if not response.get("ok", False):
            raise RuntimeError(response.get("message") or f"{tool} failed")
        return response

    return asyncio.run(run())


class AtlasBackend:
    def __init__(self, provider_id):
        if not (PROTO_DIR / "gripper_pb2.py").is_file():
            raise RuntimeError(
                "gripper_pb2.py not found; run bash build.sh first and make "
                "sure rbnx-boot/cache/skill-pick-rbnx is built"
            )
        sys.path.insert(0, str(PROTO_DIR))
        try:
            import grpc
            from google.protobuf.json_format import MessageToDict
            from gripper_pb2 import (
                GetGripperState_Request,
                GetGripperState_Response,
            )
        except ImportError as exc:
            raise RuntimeError(
                f"missing dependency {exc}; run with the deployment virtual "
                "environment: .venv/bin/python tools/gripper_state_probe.py"
            ) from exc
        self.grpc = grpc
        self.MessageToDict = MessageToDict
        self.GetGripperState_Request = GetGripperState_Request
        (endpoint, method), self.mcp_endpoints = discover(provider_id)
        self.description = f"{provider_id} @ {endpoint}"
        self.channel = grpc.insecure_channel(endpoint)
        self.rpc = self.channel.unary_unary(
            method,
            request_serializer=GetGripperState_Request.SerializeToString,
            response_deserializer=GetGripperState_Response.FromString,
        )

    def sample(self):
        response = self.rpc(self.GetGripperState_Request(), timeout=5)
        payload = self.MessageToDict(
            response,
            preserving_proto_field_name=True,
            always_print_fields_with_no_presence=True,
        )
        if not payload.get("ok", False):
            raise RuntimeError(payload.get("message") or "get_state returned ok=false")
        state = payload.get("state") or {}
        stamp = state.get("stamp") or {}
        return {
            "grasp_state": int(state.get("grasp_state", 0)),
            "motion_state": int(state.get("motion_state", 0)),
            "opening_width_valid": bool(state.get("opening_width_valid", False)),
            "opening_width_m": float(state.get("opening_width_m", 0.0)),
            "stamp_sec": int(stamp.get("sec", 0)),
            "stamp_nanosec": int(stamp.get("nanosec", 0)),
            "faults": list(payload.get("faults") or []),
        }

    def action(self, action):
        url = self.mcp_endpoints.get(action)
        if not url:
            raise RuntimeError(f"cannot find the MCP endpoint for {action}")
        arguments = {"relative_speed": 0.0}
        if action == "grip":
            arguments.update(
                relative_effort=0.0,
                expected_object_width_valid=False,
                expected_object_width_m=0.0,
            )
        return mcp_call(url, action, arguments)

    def close(self):
        self.channel.close()


def map_device_state(raw):
    """Map TG-9801 register 0x0006 to the GraspState/MotionState enums."""
    if raw is None:
        return 0, 0
    raw = int(raw)
    if raw == 0:
        return 1, 2  # NOT_HOLDING / STOPPED
    if raw == 1:
        return 1, 1  # NOT_HOLDING / MOVING
    if raw == 2:
        return 2, 2  # HOLDING / STOPPED
    if raw == 3:
        return 2, 2  # slip detection / anti-slip monitoring -> HOLDING / STOPPED
    return 0, 0


class DirectBackend:
    """Direct JAKA controller connection when Robonix is not running, accessing the TG-9801 over the end-effector RS485."""

    def __init__(self, ip, force, speed):
        arm_package, gripper_package = locate_packages()
        for package in (arm_package, gripper_package):
            if str(package) not in sys.path:
                sys.path.insert(0, str(package))
        try:
            from jaka_arm import jaka_sdk  # noqa: F401
            import jkrc
            from jaka_arm.rs485 import Rs485Transport
            from jaka_gripper.gripper import Tg9801Gripper
        except ImportError as exc:
            raise SystemExit(
                f"failed to import JAKA SDK/gripper package: {exc}; use the Python 3.10 deployment virtual environment "
                ".venv/bin/python"
            ) from exc
        self.speed = int(speed)
        self.force = int(force)
        self.description = f"jaka_gripper direct @ {ip}"
        print(
            f"[direct] connecting to JAKA controller {ip} (grip force {self.force}, "
            f"speed {self.speed})...",
            flush=True,
        )
        self._rc = jkrc.RC(ip)
        ret = self._rc.login()
        if ret[0] != 0:
            raise SystemExit(f"[direct] JAKA login failed: {ret}")
        self._transport = Rs485Transport(self._rc, rc_lock=threading.RLock())
        self._transport.configure()
        self._gripper = Tg9801Gripper(self._transport)
        current = self._gripper.read_current()
        if not current:
            print(
                "[direct] gripper not ready; powering on the controller and initializing the RS485 channel...",
                flush=True,
            )
            self._rc.power_on()
            time.sleep(2)
            self._transport.configure()
        else:
            print(f"[direct] controller powered on, gripper current {current} mA", flush=True)
        self._gripper.set_target_force(self.force)
        open_pos = self._gripper.read_open_position()
        close_pos = self._gripper.read_close_position()
        valid = (
            open_pos is not None
            and close_pos is not None
            and open_pos != close_pos
            and 0 <= open_pos <= 1000
            and 0 <= close_pos <= 1000
        )
        if valid:
            self.open_pos, self.close_pos = open_pos, close_pos
            print(
                f"[direct] gripper stroke: open={open_pos} close={close_pos}",
                flush=True,
            )
        else:
            self.open_pos, self.close_pos = 0, 1000
            print(
                f"[direct] invalid stroke read (open={open_pos}, close={close_pos}); "
                "using defaults open=0 close=1000",
                flush=True,
            )
        print(
            "[direct] direct mode reads RS485 registers one by one per sample, about 2-3 seconds each",
            flush=True,
        )
        print(
            "[direct] raw register 0x0006: 0=normal 1=motion 2=firm grasp "
            "3=slip detection (anti-slip, mapped to standard HOLDING)",
            flush=True,
        )

    def _opening(self, pos):
        if pos is None:
            return False, 0.0
        span = self.open_pos - self.close_pos
        if span == 0:
            return True, 0.0
        ratio = (pos - self.close_pos) / span
        ratio = max(0.0, min(1.0, ratio))
        return True, ratio * GRIPPER_STROKE_M

    def sample(self):
        raw = self._gripper.read_state()
        pos = self._gripper.read_position()
        grasp, motion = map_device_state(raw)
        valid, width = self._opening(pos)
        now = time.time()
        faults = []
        if raw is None:
            faults.append("state read failed")
        if pos is None:
            faults.append("position read failed")
        return {
            "grasp_state": grasp,
            "motion_state": motion,
            "device_state": int(raw) if raw is not None else None,
            "opening_width_valid": valid,
            "opening_width_m": width,
            "stamp_sec": int(now),
            "stamp_nanosec": int((now - int(now)) * 1e9),
            "faults": faults,
        }

    def action(self, action):
        if action == "grip":
            result = self._gripper.grip(self.speed)
        else:
            result = self._gripper.release(self.speed)
        ok = result == 0
        return {
            "ok": ok,
            "message": "" if ok else f"send_tio_rs_command returned {result}",
        }

    def close(self):
        self._rc.logout()


class GripperActions:
    """Alternate grip / open on Space; actions run in the background so sampling is not blocked."""

    def __init__(self, backend, print_lock):
        self.backend = backend
        self.print_lock = print_lock
        self.busy = threading.Lock()
        self.next_action = "grip"

    def say(self, message):
        with self.print_lock:
            print(message, flush=True)

    def toggle(self):
        if not self.busy.acquire(blocking=False):
            self.say("[action] previous gripper command has not finished; ignoring this Space")
            return
        action = self.next_action
        self.next_action = "open" if action == "grip" else "grip"
        self.say(
            f"[space] sending {action} (next Space={self.next_action})"
        )
        threading.Thread(
            target=self._run,
            args=(action,),
            daemon=True,
            name=f"gripper-{action}",
        ).start()

    def _run(self, action):
        try:
            try:
                response = self.backend.action(action)
            except Exception as exc:  # noqa: BLE001
                self.say(f"[action] {action} failed: {exc}")
                return
            stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            self.say(
                f"[action] {stamp} {action} returned ok={response.get('ok')} "
                f"message={response.get('message', '')!r}"
            )
        finally:
            self.busy.release()


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Continuously sample gripper state; Space alternates grip/open. "
            "Falls back to a direct JAKA controller connection when Robonix is not running."
        )
    )
    parser.add_argument("--provider", default="jaka_gripper")
    parser.add_argument(
        "--direct",
        action="store_true",
        help="skip Robonix and connect to the JAKA controller directly via jkrc",
    )
    parser.add_argument(
        "--ip",
        help="controller IP for direct mode (defaults to reading robonix_manifest.yaml)",
    )
    parser.add_argument(
        "--interval", type=float, default=0.2, help="sampling interval in seconds (default 0.2)"
    )
    parser.add_argument("--csv", type=Path, help="write newly collected samples to a CSV file")
    args = parser.parse_args()
    if args.interval <= 0:
        parser.error("--interval must be greater than 0")
    return args


def main():
    args = parse_args()
    if not sys.stdin.isatty():
        raise SystemExit("run in an interactive terminal (keyboard input is required)")

    backend = None
    if not args.direct:
        try:
            backend = AtlasBackend(args.provider)
        except Exception as exc:  # noqa: BLE001
            print(
                f"Robonix/Atlas unavailable ({exc}); falling back to a direct JAKA controller connection...",
                flush=True,
            )
    if backend is None:
        manifest_ip, force, speed = load_manifest_jaka_config()
        backend = DirectBackend(args.ip or manifest_ip, force, speed)

    print_lock = threading.Lock()
    actions = GripperActions(backend, print_lock)

    csv_file = None
    csv_writer = None
    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        csv_file = args.csv.open("w", newline="", encoding="utf-8")
        csv_writer = csv.DictWriter(
            csv_file,
            fieldnames=[
                "wall_time",
                "elapsed_s",
                "grasp_state",
                "grasp_name",
                "motion_state",
                "motion_name",
                "opening_width_m",
                "opening_width_valid",
                "sample_unix_s",
                "sample_age_s",
                "faults",
                "device_state",
                "device_state_name",
            ],
        )
        csv_writer.writeheader()

    def say(message):
        with print_lock:
            print(message, flush=True)

    start = time.monotonic()
    last_sample_key = None
    last_transition = None
    sample_count = 0
    new_sample_count = 0
    previous_time = start
    previous_state = None
    durations = {0: 0.0, 1: 0.0, 2: 0.0, 3: 0.0}
    transitions = []
    holding_runs = []
    holding_start = None

    say(f"Sampling {backend.description}, interval {args.interval:.2f}s"
        + (f", CSV -> {args.csv}" if args.csv else ""))
    say(
        "Attributes: grasp_state: 1=NOT_HOLDING 2=HOLDING(firm grip) 3=SLIPPING(slipping); "
        "motion_state: 1=MOVING 2=STOPPED"
    )
    say("Keys: Space = close gripper / press again = open, alternating; q/Esc/Ctrl+C = quit")
    if isinstance(backend, DirectBackend):
        say("Note: direct mode connects to and configures the JAKA controller and gripper; make sure the arm is idle and the area is safe")

    fd = sys.stdin.fileno()
    old_termios = termios.tcgetattr(fd)
    next_tick = start
    try:
        tty.setcbreak(fd)
        while True:
            now = time.monotonic()
            timeout = max(0.0, next_tick - now)
            if select.select([fd], [], [], timeout)[0]:
                char = os.read(fd, 1).decode(errors="ignore")
                if char == "":
                    break
                if char == " ":
                    actions.toggle()
                elif char in ("q", "Q", "\x1b", "\x03"):
                    break
                continue
            now = time.monotonic()
            if now < next_tick:
                continue
            next_tick += args.interval
            if next_tick < now:
                next_tick = now + args.interval
            sample = backend.sample()
            sample_count += 1
            elapsed = time.monotonic() - start
            grasp = sample["grasp_state"]
            motion = sample["motion_state"]

            # Track how much time falls into each grasp_state (adjacent-sample difference approximation).
            if previous_state is not None:
                durations[previous_state] = durations.get(
                    previous_state, 0.0
                ) + max(0.0, elapsed - previous_time)
            previous_time = elapsed
            previous_state = grasp

            pair = (grasp, motion)
            if last_transition is not None and pair != last_transition:
                transitions.append((elapsed, last_transition, pair))
            if grasp == 2 and holding_start is None:
                holding_start = elapsed
            if grasp != 2 and holding_start is not None:
                holding_runs.append((holding_start, elapsed))
                holding_start = None
            last_transition = pair

            sample_key = (
                sample["stamp_sec"],
                sample["stamp_nanosec"],
                grasp,
                motion,
                sample["opening_width_valid"],
                round(sample["opening_width_m"], 6),
            )
            if sample_key != last_sample_key:
                last_sample_key = sample_key
                new_sample_count += 1
                sample_wall = time.time()
                stamp_unix = sample["stamp_sec"] + sample["stamp_nanosec"] / 1e9
                age = sample_wall - stamp_unix
                width = (
                    f"{sample['opening_width_m'] * 1000:.1f}mm"
                    if sample["opening_width_valid"]
                    else "invalid"
                )
                faults = sample["faults"]
                line = (
                    f"t=+{elapsed:6.2f}s {datetime.now().strftime('%H:%M:%S.%f')[:-3]} "
                    f"grasp={grasp} {label(GRASP_LABELS, grasp)} "
                    f"motion={motion} {label(MOTION_LABELS, motion)} "
                    f"width={width} age={age:.1f}s"
                )
                if faults:
                    line += f" faults={faults}"
                if "device_state" in sample:
                    raw = sample["device_state"]
                    line += (
                        f" raw={raw} {label(RAW_STATE_LABELS, raw)}"
                        if raw is not None
                        else " raw=None"
                    )
                say(line)
                if csv_writer:
                    csv_writer.writerow(
                        {
                            "wall_time": datetime.fromtimestamp(
                                sample_wall
                            ).isoformat(timespec="milliseconds"),
                            "elapsed_s": f"{elapsed:.3f}",
                            "grasp_state": grasp,
                            "grasp_name": GRASP_LABELS.get(grasp, "UNKNOWN"),
                            "motion_state": motion,
                            "motion_name": MOTION_LABELS.get(motion, "UNKNOWN"),
                            "opening_width_m": f"{sample['opening_width_m']:.6f}",
                            "opening_width_valid": sample["opening_width_valid"],
                            "sample_unix_s": f"{stamp_unix:.6f}",
                            "sample_age_s": f"{age:.3f}",
                            "faults": ";".join(str(item) for item in faults),
                            "device_state": sample.get("device_state", ""),
                            "device_state_name": (
                                RAW_STATE_LABELS.get(sample["device_state"], "")
                                if sample.get("device_state") is not None
                                else ""
                            ),
                        }
                    )
                    csv_file.flush()
    except KeyboardInterrupt:
        say("\nCtrl+C received, stopping sampling")
    except Exception as exc:  # noqa: BLE001
        say(f"sampling failed: {exc}")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_termios)
        if previous_state is not None:
            end_elapsed = time.monotonic() - start
            durations[previous_state] = durations.get(
                previous_state, 0.0
            ) + max(0.0, end_elapsed - previous_time)
            if holding_start is not None:
                holding_runs.append((holding_start, end_elapsed))
        backend.close()
        if csv_file:
            csv_file.close()

    total = sum(durations.values())
    print("\n=== Summary ===")
    print(
        f"Duration about {total:.1f}s, {sample_count} polls, {new_sample_count} newly collected samples"
    )
    for state in (1, 2, 3):
        seconds = durations.get(state, 0.0)
        percent = (100.0 * seconds / total) if total > 0 else 0.0
        print(
            f"  {label(GRASP_LABELS, state)}: {seconds:.1f}s ({percent:.0f}%)"
        )
    if transitions:
        print("State transitions:")
        for when, old, new in transitions:
            print(
                f"  t=+{when:.2f}s "
                f"{label(GRASP_LABELS, old[0])}/{label(MOTION_LABELS, old[1])} -> "
                f"{label(GRASP_LABELS, new[0])}/{label(MOTION_LABELS, new[1])}"
            )
    if holding_runs:
        longest = max(end - begin for begin, end in holding_runs)
        print(
            f"detected {len(holding_runs)} HOLDING(firm grip) run(s), "
            f"longest continuous {longest:.2f}s"
        )
    else:
        print("No HOLDING(firm grip) (grasp_state=2) occurred in this capture")


if __name__ == "__main__":
    main()
