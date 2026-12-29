# SPDX-License-Identifier: MulanPSL-2.0
"""Run three skill workers against local Atlas and simulated devices over a Unix socket."""
import asyncio
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch
import uuid

import atlas_pb2
import atlas_pb2_grpc
import grpc
import numpy as np
import pytest
import robonix_contracts_pb2_grpc as contracts
import sensor_msgs_pb2
from handeye.geometry import pose_to_transform, target_flange, transform_to_pose
from nova5_wrist import capture_metadata
from nova5_wrist.calibration import load_calibration
from pgi_hand.motion import PGISettings, target_from_width
from robonix_device_guard import Guard
from scipy.spatial.transform import Rotation

from pick_return import driver, session


# Both sides use the same monotonic clock. RPC deadlines and process waits stay on wall time.
CLOCK_RATE = 1 if os.environ.get("NOVA5_TEST_REALTIME") == "1" else 3


class Devices(atlas_pb2_grpc.AtlasServicer):
    def __init__(self, folder):
        config, _, _, signature = load_calibration(folder.parent / "config.json")
        self.config_hash, setup_hash = signature
        self.camera_metadata = (
            ("x-robonix-arm-session", self.session()),
            ("x-robonix-config-sha256", self.config_hash),
            ("x-robonix-setup-sha256", setup_hash),
        )
        self.pose_stability = config["robot"]["pose_stability"]
        self.arm = Guard(folder, require_task_owner=True)
        self.pgi = Guard(folder, "gripper", require_task_owner=True)
        self.arm.publish_session(self.session(), self.config_hash)
        self.pgi.publish_session("pgi-session", self.config_hash)
        self.tcp = pose_to_transform([0, 0, 174, 0, 0, 0])
        self.flange = [500, -30, 424, 180, 0, 180]
        self.position = self.target = 1000
        self.grip = 1
        self.ready = True
        self.preparations = 0
        self.sequence = 0
        self.last_feedback = 0.
        self.commands = []
        self.frames = 0
        self.pause_at = None
        self.paused = threading.Event()
        self.resume = threading.Event()
        self.bindings = {}

    def ConnectCapability(self, request, context):
        category = request.contract_id.split("/")[2]
        expected = {"arm": "nova5_arm",
                    "gripper": "nova5_gripper", "camera": "nova5_wrist_rgb"}
        assert request.provider_id == expected[category]
        key = uuid.uuid4().hex
        self.bindings[key] = request.contract_id
        return atlas_pb2.ConnectCapabilityResponse(channel_id=key, endpoint="127.0.0.1:50052")

    def DisconnectCapability(self, request, context):
        self.bindings.pop(request.channel_id)
        return atlas_pb2.DisconnectCapabilityResponse(was_open=True)

    def session(self):
        return "arm-session"

    def status(self, after, session):
        assert not session or session == self.session()
        assert after == -1 or after == self.sequence
        now = time.monotonic() * CLOCK_RATE
        rows = []
        # Include the feedback accumulated during gripper contact confirmation.
        stamps = [now] if after == -1 else [*np.arange(self.last_feedback + .02, now, .02), now]
        for stamp in stamps:
            self.sequence += 1
            spike = self.pose_stability and self.sequence % 4 == 0
            rows.append(dict(sequence=self.sequence, received_at=stamp,
                             controller_timestamp=self.sequence, flange_pose_mm_deg=self.flange,
                             state=dict(enabled=True, mode=5, capture_idle=True, stationary=not spike,
                                        joint_position_deg=[1, 2, 3, 4, 5, 6],
                                        joint_speed_deg_s=[.02, 0., 0., 0., 0., 0.],
                                        tcp_linear_mm_s=[0., 0., .14 if spike else -.01], error=False)))
        self.last_feedback = now
        return dict(session_id=self.session(), arm_samples=rows, busy=False, fault="")

    def move_tcp(self, xyz, quaternion, context, session):
        with self.arm.operation():
            self.arm.check_command(context, True, self.session(), self.config_hash)
            assert session == self.session()
            target = np.eye(4)
            target[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
            target[:3, 3] = np.array(xyz) * 1000
            self.flange = transform_to_pose(target_flange(target, self.tcp))
            self.commands.append(("arm", round(xyz[2]*1000)))

    def pgi_status(self, session):
        assert session in ("", "pgi-session")
        hand = dict(initialization_raw=1, io_mode_raw=0, force_setpoint_percent=20,
                    speed_setpoint_percent=1, position_raw=self.position, grip_status_raw=self.grip,
                    target_position_raw=self.target)
        if not self.ready:
            hand.update(initialization_raw=0, force_setpoint_percent=100, speed_setpoint_percent=100)
        return SimpleNamespace(hand=hand, stamp_ns=time.time_ns(), session_id="pgi-session",
                               fault="" if self.ready else "PGI initialization or IO mode is invalid")

    def prepare(self, session, context):
        with self.pgi.operation():
            assert session == "pgi-session" and self.grip == 1 and self.position == self.target
            self.pgi.check_command(context, True, session, self.config_hash)
            self.preparations += 1
            self.ready = True

    def move(self, opening_width_m, context):
        with self.pgi.operation():
            self.pgi.check_command(context, True, "pgi-session", self.config_hash)
            self.target = target_from_width(opening_width_m)
            assert self.target == (0 if self.position == 1000 else 1000)
            self.position = max(452, self.target)
            self.grip = 2 if self.target < 452 else 1
            self.commands.append(("gripper", opening_width_m))

    def image(self, context):
        sample = {"T_base_flange": pose_to_transform(self.flange).tolist(), "capture_stability": {}}
        context.set_trailing_metadata(self.camera_metadata + (capture_metadata(sample),))
        self.frames += 1
        if self.frames == self.pause_at:
            self.paused.set()
            assert self.resume.wait(5), "Test did not release the simulated snapshot"
        time.sleep(1.05 / CLOCK_RATE)
        pixels = np.zeros((480, 640, 3), np.uint8)
        # Calibrated 60 x 40 mm top face at (500, -30, 50) from two heights.
        if self.frames == 1:
            pixels[180:301, 200:381, 2] = 255
        else:
            pixels[160:321, 160:401, 2] = 255
        image = sensor_msgs_pb2.Image(width=640, height=480, step=1920,
                                      encoding="bgr8", data=pixels.tobytes())
        image.header.frame_id = "nova5_wrist_camera_optical"
        return image


@pytest.fixture
def deployed(installation, monkeypatch):
    repo = Path(__file__).resolve().parents[5]
    for pkg in ("arm/dobot_nova", "gripper/dh_pgi", "camera/orbbec"):
        monkeypatch.syspath_prepend(str(repo / "primitives" / pkg))
    # Only the simulated server hosts the camera, never the skill workers.
    monkeypatch.syspath_prepend(str(repo / "robots/dobot-nova5/primitives/wrist_camera"))
    from dobot_nova import driver as arm
    from dh_pgi import driver as pgi
    from wrist_rgb import driver as wrist

    devices = Devices(installation.parent / "operations")
    monkeypatch.setattr(arm, "hardware", devices)
    monkeypatch.setattr(pgi, "hardware", SimpleNamespace(
        settings=PGISettings(), session=lambda: "pgi-session", status=devices.pgi_status,
        prepare=devices.prepare, move=devices.move))
    monkeypatch.setattr(wrist, "_run_worker", devices.image)
    monkeypatch.setattr(wrist, "_active", threading.Event())
    wrist._active.set()
    address = "unix-abstract:nova5-" + uuid.uuid4().hex
    monkeypatch.setenv("TEST_SOCKET", address)
    monkeypatch.setenv("TEST_CLOCK_RATE", str(CLOCK_RATE))
    monkeypatch.setenv("VLM_MODEL", "test/vision")
    monkeypatch.setenv("VLM_BASE_URL", "https://offline.invalid/v1")
    monkeypatch.setenv("VLM_API_KEY", "offline")
    generated = Path(atlas_pb2.__file__).parent.parent
    monkeypatch.setenv("PYTHONPATH", f"{generated}/proto_gen:{generated}/robonix_mcp_types")
    monkeypatch.setattr(driver, "_script", Path(__file__).with_name("offline_worker.py"))
    monkeypatch.setattr(driver, "_run", None)
    assert isinstance(driver.initialize({"settings": str(installation)}), driver.Ok)
    assert isinstance(driver.activate(), driver.Ok)
    with ThreadPoolExecutor(max_workers=6) as pool:
        server = grpc.server(pool)
        atlas_pb2_grpc.add_AtlasServicer_to_server(devices, server)
        for name, handler in [
            ("ArmDobotNovaStatus", dict(GetStatus=arm.status)),
            ("ArmPosCommand", dict(PosCommand=arm.pos_command)),
            ("GripperDhPgiStatus", dict(GetStatus=pgi.status)),
            ("GripperDhPgiPrepare", dict(Prepare=pgi.prepare)),
            ("GripperInfo", dict(GetGripperInfo=pgi.info)),
            ("GripperMove", dict(Move=pgi.move)),
            ("CameraSnapshot", dict(GetCameraImage=wrist.snapshot)),
        ]:
            register = getattr(contracts, f"add_RobonixPrimitive{name}Servicer_to_server")
            register(SimpleNamespace(**handler), server)
        server.add_insecure_port(address)
        server.start()
        try:
            yield devices
        finally:
            devices.resume.set()
            driver.deactivate()
            server.stop(0).wait()
            devices.arm.close()
            devices.pgi.close()


@pytest.mark.parametrize("installation", [False, True], indirect=True)
def test_three_workers_with_calibrated_rgb_and_independent_sessions(installation, deployed):
    deployed.ready = False
    owner = installation.parent / "operations/owner"
    for action in ("pick", "place", "home"):
        args = {"target": "box"} if action == "pick" else {}
        asyncio.run(driver.skill._mcp_app.call_tool(action, args))
        run = driver._run
        run["process"].wait(timeout=35)
        asyncio.run(driver.skill._mcp_app.call_tool("status", {"run_id": run["id"]}))
        assert run["state"] == "SUCCEEDED", (run["folder"] / "run.log").read_text()[-1600:]
        state = session.read(session.state_path(installation))
        assert state["phase"] == session.AFTER[action]
        assert state["hardware_session"] == "arm-session"
        assert state["gripper_session"] == "pgi-session"
        assert not deployed.bindings
        assert deployed.preparations == 1 and deployed.ready
        if action == "pick":
            np.testing.assert_allclose(state["xy"], [500, -30], atol=1e-5)
            assert deployed.commands[-1] == ("arm", 65) and deployed.grip == 2
            if deployed.pose_stability:
                # A new explicit place uses live sessions, while retaining the actual box location.
                state.update(hardware_session="previous-arm", gripper_session="previous-gripper")
                session.write(session.state_path(installation), state)
        if action == "place":
            assert deployed.commands[-1] == ("arm", 202) and deployed.grip == 1
        if action != "home":
            assert owner.read_text() == state["task_id"]
    assert not owner.exists()
    assert deployed.frames == 7
    widths = [v for kind, v in deployed.commands if kind == "gripper"]
    assert widths == [0.0, 0.080]
    np.testing.assert_allclose(deployed.flange[:3], [510, -30, 424], atol=1e-5)


@pytest.mark.parametrize("installation,case,expected", [
    (False, None, "CANCELED"), (True, None, "CANCELED"),
    (False, "speed", "FAILED"), (True, "speed", "FAILED"),
    (True, "drift", "CANCELED"), (True, "pending", "FAILED"), (True, "gripper", "FAILED"),
], indirect=["installation"])
def test_cancel_requires_verified_stop_and_never_continues(installation, deployed, case, expected, monkeypatch):
    deployed.pause_at = 1
    driver.pick(driver.Run_Request(target="box"))
    run = driver._run
    assert deployed.paused.wait(12)
    asyncio.run(driver.skill._mcp_app.call_tool("cancel", {"run_id": run["id"]}))
    if case in ("speed", "drift"):
        status = deployed.status

        def noisy_feedback(after, session):
            reply = status(after, session)
            for row in reply["arm_samples"]:
                row["state"].update(stationary=False, tcp_linear_mm_s=[.49, 0., 0.],
                                    joint_speed_deg_s=[.5 if case == "speed" else .22] * 6)
                if case == "drift" and row["sequence"] % 2:
                    row["state"]["joint_position_deg"][0] += .18
            return reply

        monkeypatch.setattr(deployed, "status", noisy_feedback)
    elif case == "pending":
        deployed.arm.mark_pending()
    elif case == "gripper":
        deployed.grip = 3
    deployed.resume.set()
    assert run["canceled"]
    run["process"].wait(timeout=12)
    reply = driver.status(driver.GetStatus_Request(run_id=run["id"]))
    assert reply.state == expected, (run["folder"] / "run.log").read_text()[-1000:]
    if expected == "CANCELED":
        assert session.read(session.state_path(installation))["canceled"] is True
    if case == "pending":
        assert deployed.arm.pending()
    assert not deployed.commands and not deployed.bindings
    assert session.read(session.state_path(installation))["phase"] == "FAILED"
    assert (installation.parent / "operations/owner").is_file()
    with pytest.raises(RuntimeError, match="Cannot place"):
        driver.place(driver.Continue_Request())


@pytest.mark.parametrize("invalid", ["wrong_calibration", "missing_config", "duplicate_session"])
def test_invalid_snapshot_metadata_never_moves(installation, deployed, invalid):
    arm, config, setup = deployed.camera_metadata
    deployed.camera_metadata = {
        "wrong_calibration": (arm, config, (setup[0], "a" * 64)),
        "missing_config": (arm, setup),
        "duplicate_session": (arm, arm, config, setup),
    }[invalid]
    driver.pick(driver.Run_Request(target="box"))
    run = driver._run
    run["process"].wait(timeout=15)
    assert driver.status(driver.GetStatus_Request(run_id=run["id"])).state == "FAILED"
    assert "calibration mismatch" in (run["folder"] / "run.log").read_text()
    assert deployed.frames == 1 and not deployed.commands
    assert session.read(session.state_path(installation))["phase"] == "FAILED"


@pytest.mark.parametrize("case", ["transient", "persistent", "contact", "partly_open", "decline", "after_open",
                                  "invalid_corners", "missing_key", "low", "lost_open_reply", "lost_arm_reply",
                                  "drift", "fault_after_image"])
def test_failed_pick_requires_verified_empty_state(installation, deployed, monkeypatch, case):
    status = deployed.status

    def controller_fault(after, session):
        reply = status(after, session)
        for row in reply["arm_samples"]:
            if row["sequence"] == 1 or case == "persistent":
                row["state"].update(capture_idle=False, error=True)
        return reply

    if case in ("decline", "after_open"):
        monkeypatch.setenv("TEST_DECLINE_VIEW", "1")
    elif case in ("drift", "fault_after_image"):
        monkeypatch.setenv("TEST_DECLINE_VIEW", "1")

        def shift_after_image(after, session):
            if deployed.frames == 1 and after == -1:
                if case == "drift":
                    deployed.flange[0] = 501
                else:
                    deployed.arm.mark_pending(stop_failed=True)
            return status(after, session)

        monkeypatch.setattr(deployed, "status", shift_after_image)
    elif case == "lost_arm_reply":
        move_tcp = deployed.move_tcp

        def lose_arm_reply(xyz, quaternion, context, session):
            move_tcp(xyz, quaternion, context, session)
            context.abort(grpc.StatusCode.UNAVAILABLE, "lost reply")

        monkeypatch.setattr(deployed, "move_tcp", lose_arm_reply)
    elif case == "invalid_corners":
        monkeypatch.setenv("TEST_INVALID_CORNERS", "1")
    elif case == "missing_key":
        monkeypatch.delenv("VLM_API_KEY")
    elif case == "lost_open_reply":
        from dh_pgi import driver as pgi

        move = pgi.hardware.move

        def lose_reply(width, context):
            move(width, context)
            context.abort(grpc.StatusCode.UNAVAILABLE, "lost reply")

        monkeypatch.setattr(pgi.hardware, "move", lose_reply)
    elif case in ("transient", "persistent", "partly_open"):
        monkeypatch.setattr(deployed, "status", controller_fault)
    if case == "contact":
        deployed.grip = 2
    if case in ("partly_open", "after_open", "lost_open_reply"):
        deployed.position = deployed.target = 980
    if case == "low":
        deployed.flange[2] = 249

    driver.pick(driver.Run_Request(target="box"))
    run = driver._run
    run["process"].wait(timeout=15)
    reply = driver.status(driver.GetStatus_Request(run_id=run["id"]))
    assert reply.state == "FAILED"
    assert len(deployed.commands) == int(case in ("after_open", "lost_open_reply", "lost_arm_reply"))
    if case == "lost_open_reply":
        assert deployed.position == 1000 and deployed.grip == 1
    assert deployed.frames == int(case in ("decline", "after_open", "invalid_corners", "lost_arm_reply",
                                            "drift", "fault_after_image"))
    owner = installation.parent / "operations/owner"
    failed = session.read(run["journal"])
    assert failed["phase"] == "FAILED"
    assert "target_tcp_mm_deg" not in failed and "empty_pose" not in failed
    with pytest.raises(RuntimeError, match="Cannot place"):
        driver.place(driver.Continue_Request())
    if case in ("persistent", "contact", "low", "fault_after_image"):
        commands = list(deployed.commands)
        driver.start_action("pick")
        attempt = driver._run
        assert attempt["id"] != run["id"]
        attempt["process"].wait(timeout=20)
        assert driver.status(driver.GetStatus_Request(run_id=attempt["id"])).state == "FAILED"
        assert deployed.commands == commands
    if case in ("transient", "persistent", "lost_open_reply", "lost_arm_reply"):
        monkeypatch.setattr(deployed, "status", status)
        if case == "lost_arm_reply":
            monkeypatch.setattr(deployed, "move_tcp", move_tcp)
        if case == "lost_open_reply":
            monkeypatch.setattr(pgi.hardware, "move", move)
        deployed.frames = 0
        driver.pick(driver.Run_Request(target="box"))
        attempt = driver._run
        assert attempt["id"] != run["id"]
        attempt["process"].wait(timeout=35)
        result = driver.status(driver.GetStatus_Request(run_id=attempt["id"]))
        assert result.state == "SUCCEEDED", (attempt["folder"] / "run.log").read_text()[-700:]
        assert owner.read_text() != failed["task_id"]
        assert session.read(run["journal"])["phase"] == "HOLDING"


@pytest.mark.parametrize("installation", [True], indirect=True)
@pytest.mark.parametrize("case", ["lost", "canceled", "interrupted", "busy", "pending", "gripper", "arm",
                                 "wrong_owner", "session", "alarm", "contact", "queue"])
def test_new_pick_uses_current_devices(installation, deployed, case):
    journal = session.state_path(installation)
    prior = dict(phase="RUNNING" if case == "interrupted" else "FAILED", action="pick",
                 run="previous", task_id="old", canceled=case == "canceled",
                 hardware_session="old-arm", gripper_session="old-gripper", fingerprint="old",
                 target_tcp_mm_deg=[0] * 6)
    session.write(journal, prior)
    directory = installation.parent / "operations"
    owner = directory / "owner"
    owner.write_text("other" if case == "wrong_owner" else "old")
    owner.chmod(0o600)
    if case == "interrupted":
        session.write(journal.with_suffix(".pending"), {"run": "previous"})
    if case in ("lost", "canceled", "interrupted"):
        for name in ("pending", "arm.unconfirmed", "gripper.unconfirmed"):
            (directory / name).touch(mode=0o600)
    elif case == "busy":
        with deployed.arm.operation(), pytest.raises(RuntimeError):
            with session.action_state(installation, "pick"):
                pytest.fail("A live device operation must exclude a new command")
        return
    elif case == "pending":
        deployed.arm.mark_pending()
    elif case in ("gripper", "arm"):
        (deployed.arm if case == "arm" else deployed.pgi).mark_pending(stop_failed=True)
    elif case == "session":
        deployed.pgi.publish_session("stale", deployed.config_hash)
    elif case in ("alarm", "queue"):
        original = deployed.status

        def faulted(after, session):
            reply = original(after, session)
            if case == "alarm":
                return dict(reply, fault="controller fault")
            for row in reply["arm_samples"]:
                row["state"]["capture_idle"] = False
            return reply

        deployed.status = faulted
    elif case == "contact":
        deployed.grip, deployed.position = 2, 460
    with pytest.raises(RuntimeError):
        driver.start_action("place")
    driver.start_action("pick")
    run = driver._run
    if case == "lost":
        with pytest.raises(RuntimeError, match="already running"):
            driver.start_action("pick")
    run["process"].wait(timeout=35)
    reply = driver.status(driver.GetStatus_Request(run_id=run["id"]))
    if case in ("lost", "canceled", "interrupted"):
        assert reply.state == "SUCCEEDED", (run["folder"] / "run.log").read_text()[-1000:]
        assert owner.read_text() != "old"
        assert session.read(journal)["phase"] == "HOLDING"
    else:
        assert reply.state == "FAILED" and not deployed.commands
        if case != "session":
            assert not deployed.frames
        if case in ("wrong_owner", "pending", "arm", "gripper"):
            assert session.read(journal) == prior


def invoke(action):
    driver.start_action(action)
    run = driver._run
    run["process"].wait(timeout=35)
    return driver.status(driver.GetStatus_Request(run_id=run["id"]))


def test_place_after_failure_uses_live_grasp_and_original_pick(installation, deployed, monkeypatch):
    assert invoke("pick").state == "SUCCEEDED"
    journal = session.state_path(installation)
    picked = session.read(journal)
    commands = deployed.commands.copy()
    with monkeypatch.context() as temporary:
        temporary.delenv("VLM_API_KEY")
        assert invoke("place").state == "FAILED"
    failed = session.read(journal)
    assert failed["phase"] == "FAILED"
    for key in ("task_id", "initial_image", "initial_sha256", "xy", "hand", "pose", "fingerprint"):
        assert failed[key] == picked[key]
    assert isinstance(driver.deactivate(), driver.Ok)
    monkeypatch.setattr(driver, "_run", None)
    assert isinstance(driver.activate(), driver.Ok)
    assert invoke("home").state == "FAILED"
    assert session.read(journal) == failed
    deployed.position += 7
    assert invoke("place").state == "FAILED"
    assert "Gripper state changed" in (driver._run["folder"] / "run.log").read_text()
    assert deployed.commands == commands
    deployed.position -= 7
    assert invoke("place").state == "SUCCEEDED"
    assert session.read(journal)["phase"] == "PLACED"
    assert deployed.commands.count(("arm", 35)) == commands.count(("arm", 35)) + 1
    assert deployed.grip == 1


@pytest.mark.parametrize("stage", ["hover", "lift", "place_check", "place", "home"])
def test_failure_never_continues_the_sequence(installation, deployed, monkeypatch, stage):

    if stage in ("hover", "lift"):
        monkeypatch.setenv("TEST_DECLINE_VIEW", "2" if stage == "hover" else "4")
        action = "pick"
    else:
        assert invoke("pick").state == "SUCCEEDED"
        action = "place"
        if stage == "place_check":
            monkeypatch.setenv("TEST_DECLINE_VIEW", "1")
        elif stage == "home":
            assert invoke("place").state == "SUCCEEDED"
            action = "home"

    # Report an arm fault during final verification after placement or home arrival.
    samples = 0
    status = deployed.status

    def final_check(after, session):
        nonlocal samples
        reply = status(after, session)
        if after == -1 and ((stage == "place" and deployed.frames == 7)
                            or (stage == "home" and abs(deployed.flange[0] - 510) < .01)):
            samples += 1
            if samples == (2 if stage == "home" else 1):
                reply["arm_samples"][0]["state"].update(capture_idle=False, error=True)
        return reply

    monkeypatch.setattr(deployed, "status", final_check)
    reply = invoke(action)
    log = (driver._run["folder"] / "run.log").read_text()
    assert reply.state == "FAILED", log[-800:]
    assert ("not idle for capture" if stage in ("home", "place") else "unclear view") in log, log[-800:]
    assert session.read(driver._run["journal"])["phase"] == "FAILED"
    assert (deployed.grip == 2) == (stage == "lift")
    with pytest.raises(RuntimeError):
        driver.start_action("place")
    if stage == "home":
        assert isinstance(driver.deactivate(), driver.Ok)
        assert isinstance(driver.activate(), driver.Ok)
        deployed.frames = 0
        assert invoke("pick").state == "SUCCEEDED"


def test_late_worker_success_after_cancel_io_error_cannot_authorize_place(installation, deployed):
    deployed.pause_at = 6
    driver.pick(driver.Run_Request(target="box"))
    run = driver._run
    assert deployed.paused.wait(35)
    # Simulate a worker past its last signal check when the parent loses the write.
    with patch.object(session, "write", side_effect=OSError("disk full")), patch.object(driver.os, "killpg") as signal:
        assert driver.cancel(driver.Cancel_Request(run_id=run["id"])).accepted
        signal.assert_called_once()
    deployed.resume.set()
    assert run["process"].wait(timeout=15) == 0
    assert deployed.grip == 2
    before = list(deployed.commands)
    with patch.multiple(driver, _run=None):
        with pytest.raises(RuntimeError, match="Cannot place"):
            driver.place(driver.Continue_Request())
    assert driver.status(driver.GetStatus_Request(run_id=run["id"])).state == "FAILED"
    assert session.read(run["journal"])["phase"] == "FAILED"
    assert deployed.commands == before
