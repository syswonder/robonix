#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""arm7aix_control: ARM7AIX robot arm control service (MCP tool layer for Pilot / `rbnx chat`).

Wraps the arm7aix_controller primitive interfaces as 5 MCP tools:

  move_joint      seven-axis position target (rad)                -> /arm7aix/joint_command
  move_pose       end-effector Cartesian pose target              -> /arm7aix/pos_command
  enable_joints   enable all seven joints (hold current position) -> arm/enable RPC, enabled=true
  disable_joints  stop and disable all seven joints (drops torque) -> arm/enable RPC, enabled=false
  get_state       read cached joint/end-effector feedback         <- /arm7aix/joint_states, /arm7aix/end_pose

Scope: this package only performs "tool argument validation -> ROS 2 message
publication or canonical enable RPC" and feedback caching; joint limits,
trajectory planning, motor protocol, and fault diagnostics are all handled by
the arm7aix_controller primitive. The primitive log is at
`rbnx-boot/logs/arm7aix_controller.log`.

Note: joint_command / pos_command are input streams with no per-message completion
ack; accepted=true only means the message was published. Poll get_state to
determine whether the motion has finished.
"""
from __future__ import annotations

import logging
import math
import threading
import time

from robonix_api import ATLAS, Service, Ok, Err
from robonix_api.atlas_types import Transport

# codegen output (capabilities/lib/arm7aix_control/srv/*.srv)
from arm7aix_control_mcp import (
    MoveJoint_Request, MoveJoint_Response,
    MovePose_Request, MovePose_Response,
    EnableJoints_Request, EnableJoints_Response,
    DisableJoints_Request, DisableJoints_Response,
    GetState_Request, GetState_Response,
)

service = Service(id="arm7aix_control", namespace="robonix/service/arm7aix_control")

log = logging.getLogger("arm7aix_control")
logging.basicConfig(level=logging.INFO, format="[arm7aix_control] %(levelname)s %(message)s")

JOINT_COUNT = 7
ENABLE_CONTRACT = "robonix/primitive/arm/enable"
ENABLE_TIMEOUT_SEC = 5.0

DEFAULT_TOPICS = {
    "joint_states": "/arm7aix/joint_states",
    "end_pose": "/arm7aix/end_pose",
    "joint_command": "/arm7aix/joint_command",
    "pos_command": "/arm7aix/pos_command",
}

_state: dict = {
    # config (populated by on_init)
    "dry_run": False,
    "joint_names": tuple(f"joint{i}" for i in range(1, JOINT_COUNT + 1)),
    "topics": dict(DEFAULT_TOPICS),
    "feedback_stale_sec": 1.0,
    # Motion completion check: move_* tools wait for feedback to converge after publishing (0 = return immediately, no waiting)
    "motion_timeout_sec": 30.0,
    "joint_tolerance_rad": 0.02,
    "pose_position_tolerance_m": 0.005,
    "pose_angle_tolerance_rad": 0.03,
    # ROS 2 (lazy initialization, see _ensure_ros)
    "ros_ready": False,
    "ros_lock": threading.Lock(),
    "rclpy": None,
    "node": None,
    "executor": None,
    "spin_thread": None,
    "pubs": {},
    "msgs": {},
    # Canonical enable RPC client (lazy initialization, see _ensure_enable_client)
    "enable_lock": threading.Lock(),
    "enable_stub": None,
    "enable_atlas_channel": None,
    "enable_grpc_channel": None,
    # Feedback cache
    "cache_lock": threading.Lock(),
    "joint_state": None,
    "joint_state_t": 0.0,
    "end_pose": None,
    "end_pose_t": 0.0,
    # Feedback arrival statistics (for comparing chat / direct dispatch timing)
    "fb_stats": {"last_t": None, "max_gap_s": 0.0, "samples": 0},
}


# ── ROS 2 plumbing ───────────────────────────────────────────────────

def _on_joint_state(msg) -> None:
    now = time.monotonic()
    with _state["cache_lock"]:
        stats = _state["fb_stats"]
        previous = stats["last_t"]
        if previous is not None:
            gap = now - previous
            if gap > stats["max_gap_s"]:
                stats["max_gap_s"] = gap
        stats["last_t"] = now
        stats["samples"] += 1
        _state["joint_state"] = msg
        _state["joint_state_t"] = now


def _on_end_pose(msg) -> None:
    with _state["cache_lock"]:
        _state["end_pose"] = msg
        _state["end_pose_t"] = time.monotonic()


def _reset_fb_stats() -> None:
    with _state["cache_lock"]:
        _state["fb_stats"] = {"last_t": None, "max_gap_s": 0.0, "samples": 0}


def _fb_stats() -> tuple[int, float]:
    with _state["cache_lock"]:
        stats = _state["fb_stats"]
        return int(stats["samples"]), float(stats["max_gap_s"])


def _ensure_ros() -> None:
    """Lazily initialize the rclpy node and publishers/subscribers. Safe to call repeatedly."""
    if _state["ros_ready"]:
        return
    with _state["ros_lock"]:
        if _state["ros_ready"]:
            return
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                QoSProfile,
                ReliabilityPolicy,
            )
            from geometry_msgs.msg import Pose
            from sensor_msgs.msg import JointState
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(
                f"ROS 2 Python dependencies are unavailable (source the ROS 2 Humble environment first): {exc}"
            ) from exc

        rclpy.init(args=None)
        node = rclpy.create_node("arm7aix_control")

        # Command side: the primitive subscribes with qos=1 (reliable, depth 1); keep the same here.
        cmd_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        # Feedback side: the primitive publishes with best_effort; subscribers must use best_effort to match.
        fb_qos = QoSProfile(
            depth=5,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        topics = _state["topics"]
        _state["pubs"] = {
            "joint_command": node.create_publisher(JointState, topics["joint_command"], cmd_qos),
            "pos_command": node.create_publisher(Pose, topics["pos_command"], cmd_qos),
        }
        node.create_subscription(JointState, topics["joint_states"], _on_joint_state, fb_qos)
        node.create_subscription(Pose, topics["end_pose"], _on_end_pose, fb_qos)

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin_thread = threading.Thread(
            target=executor.spin, name="arm7aix-control-ros", daemon=True
        )
        spin_thread.start()

        _state.update(
            rclpy=rclpy,
            node=node,
            executor=executor,
            spin_thread=spin_thread,
            msgs={"JointState": JointState, "Pose": Pose},
            ros_ready=True,
        )
        log.info(
            "ROS 2 ready: pubs=%s subs=[%s, %s]",
            list(_state["pubs"]),
            topics["joint_states"],
            topics["end_pose"],
        )


def _publish(key: str, msg) -> bool:
    """Publish one message; under dry_run, log only and do not publish. Returns whether it was actually published."""
    if not _state["ros_ready"]:
        _ensure_ros()
    if _state["dry_run"]:
        log.info("dry_run: skipping publish %s -> %s", key, _state["topics"][key])
        return False
    _state["pubs"][key].publish(msg)
    return True


def _ensure_enable_client():
    """Lazily connect to the arm primitive's canonical enable gRPC service."""
    stub = _state["enable_stub"]
    if stub is not None:
        return stub
    with _state["enable_lock"]:
        if _state["enable_stub"] is not None:
            return _state["enable_stub"]
        import grpc
        import arm_pb2  # noqa: F401 - generated by codegen, used by the stub
        import robonix_contracts_pb2_grpc as contracts_grpc

        caps = ATLAS.find_capability(contract_id=ENABLE_CONTRACT, transport=Transport.GRPC)
        caps = [cap for cap in caps if cap.provider_kind.name == "PRIMITIVE"]
        if not caps:
            raise RuntimeError("no ARM7AIX arm primitive available (arm/enable gRPC)")
        cap = next((item for item in caps if item.provider_id == "arm7aix_controller"), caps[0])
        channel = service.connect_capability(cap, ENABLE_CONTRACT, Transport.GRPC)
        grpc_channel = grpc.insecure_channel(channel.endpoint)
        stub = contracts_grpc.RobonixPrimitiveArmEnableStub(grpc_channel)
        _state.update(
            enable_stub=stub,
            enable_atlas_channel=channel,
            enable_grpc_channel=grpc_channel,
        )
        log.info("connected arm7aix enable RPC @ %s", channel.endpoint)
        return stub


def _set_drive_state(enabled: bool) -> tuple[bool, str]:
    """Request a measured-confirmed drive state; return (confirmed, detail)."""
    import arm_pb2

    stub = _ensure_enable_client()
    response = stub.Enable(arm_pb2.Enable_Request(enabled=enabled), timeout=ENABLE_TIMEOUT_SEC)
    action = "enable" if enabled else "disable"
    detail = f"{action} RPC: ok={bool(response.ok)} confirmed={bool(response.confirmed)}: {response.message}"
    log.info("%s", detail)
    return bool(response.ok and response.confirmed), detail


def _stamp(node):
    return node.get_clock().now().to_msg()


def _finite(values) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def _cached_joint_state():
    """Return (JointState|None, age_sec)."""
    with _state["cache_lock"]:
        js = _state["joint_state"]
        t = _state["joint_state_t"]
    if js is None:
        return None, float("inf")
    return js, max(0.0, time.monotonic() - t)


def _cached_end_pose():
    with _state["cache_lock"]:
        pose = _state["end_pose"]
        t = _state["end_pose_t"]
    if pose is None:
        return None, float("inf")
    return pose, max(0.0, time.monotonic() - t)


def _positions_from(joint_state) -> list[float]:
    if joint_state is None:
        return [0.0] * JOINT_COUNT
    values = [float(v) for v in joint_state.position][:JOINT_COUNT]
    values.extend([0.0] * (JOINT_COUNT - len(values)))
    return values


async def _wait_joint_target(target: list[float], timeout: float):
    """Wait until the seven-axis feedback approaches target. Returns (reached, timed_out, elapsed, final_positions)."""
    import asyncio

    stale = _state["feedback_stale_sec"]
    tol = _state["joint_tolerance_rad"]
    start = time.monotonic()
    final = [0.0] * JOINT_COUNT
    while True:
        joint_state, age = _cached_joint_state()
        if joint_state is not None:
            final = _positions_from(joint_state)
            if age <= stale and all(
                abs(a - b) <= tol for a, b in zip(final, target)
            ):
                return True, False, time.monotonic() - start, final
        elapsed = time.monotonic() - start
        if elapsed >= timeout:
            return False, True, elapsed, final
        await asyncio.sleep(0.05)


async def _wait_pose_target(target: list[float], timeout: float):
    """Wait until the end-effector pose approaches target=[x,y,z,qx,qy,qz,qw]. Returns (reached, timed_out, elapsed, final_positions)."""
    import asyncio

    stale = _state["feedback_stale_sec"]
    pos_tol = _state["pose_position_tolerance_m"]
    ang_tol = _state["pose_angle_tolerance_rad"]
    start = time.monotonic()
    while True:
        pose, age = _cached_end_pose()
        final = _positions_from(_cached_joint_state()[0])
        if pose is not None and age <= stale:
            dx = pose.position.x - target[0]
            dy = pose.position.y - target[1]
            dz = pose.position.z - target[2]
            pos_err = math.sqrt(dx * dx + dy * dy + dz * dz)
            qp = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
            qt = target[3:7]
            na = math.sqrt(sum(v * v for v in qp))
            nb = math.sqrt(sum(v * v for v in qt))
            if na > 1e-9 and nb > 1e-9:
                dot = abs(sum(a * b for a, b in zip(qp, qt))) / (na * nb)
                dot = min(1.0, max(-1.0, dot))
                ang_err = 2.0 * math.acos(dot)
                if pos_err <= pos_tol and ang_err <= ang_tol:
                    return True, False, time.monotonic() - start, final
        elapsed = time.monotonic() - start
        if elapsed >= timeout:
            return False, True, elapsed, final
        await asyncio.sleep(0.05)


# ── MCP tools ────────────────────────────────────────────────────────

@service.mcp("robonix/service/arm7aix_control/move_joint")
async def move_joint(req: MoveJoint_Request) -> MoveJoint_Response:
    """Move all seven ARM7AIX joints to target positions in radians (POS_VEL mode).

    The arm may start moving immediately — confirm the workspace is clear and the
    target is reachable/within limits before using this tool. This call blocks
    until every joint is within joint_tolerance_rad of the target (reached=true)
    or motion_timeout_sec elapses (timed_out=true); final_positions are the last
    measured angles, so check them against the target. The arm primitive plans
    the trajectory with its configured limits and logs rejected targets."""
    positions = [float(v) for v in req.positions]
    if len(positions) != JOINT_COUNT:
        return MoveJoint_Response(
            accepted=False,
            detail=f"positions requires {JOINT_COUNT} joint angles, got {len(positions)}",
        )
    if not _finite(positions):
        return MoveJoint_Response(accepted=False, detail="positions contains NaN/Inf")

    joint_state, age = _cached_joint_state()
    try:
        _ensure_ros()
        _reset_fb_stats()
        JointState = _state["msgs"]["JointState"]
        msg = JointState()
        msg.header.stamp = _stamp(_state["node"])
        msg.name = list(_state["joint_names"])
        msg.position = positions
        published = _publish("joint_command", msg)
        if published:
            log.info("move_joint publish: target=%s", [round(v, 6) for v in positions])
    except Exception as exc:  # noqa: BLE001
        log.exception("move_joint publish failed")
        return MoveJoint_Response(accepted=False, detail=f"publish failed: {exc}")

    shown = ", ".join(f"{v:.4f}" for v in positions)
    before = _positions_from(joint_state)
    if not published:
        return MoveJoint_Response(
            accepted=True,
            final_positions=before,
            detail=f"DRY_RUN: joint target [{shown}] rad not published",
        )

    timeout = _state["motion_timeout_sec"]
    if timeout <= 0:
        return MoveJoint_Response(
            accepted=True,
            final_positions=before,
            detail=f"joint target [{shown}] rad published (motion_timeout_sec=0, not waiting for convergence)",
        )
    if joint_state is None or age > _state["feedback_stale_sec"]:
        return MoveJoint_Response(
            accepted=True,
            final_positions=before,
            detail=f"joint target [{shown}] rad published; no fresh joint feedback, cannot confirm convergence",
        )

    reached, timed_out, elapsed, final = await _wait_joint_target(positions, timeout)
    final = [round(v, 4) for v in final]
    if reached:
        detail = (
            f"reached in {elapsed:.2f}s: all seven joints within +/-{_state['joint_tolerance_rad']} rad tolerance; "
            f"final={final}"
        )
    elif timed_out:
        detail = (
            f"timed out after {timeout:.1f}s: still not within +/-{_state['joint_tolerance_rad']} rad; "
            f"final={final}. The target may have been rejected by the primitive "
            f"(see rbnx-boot/logs/arm7aix_controller.log)"
        )
    else:
        detail = f"joint target [{shown}] rad published; final={final}"
    samples, max_gap = _fb_stats()
    log.info(
        "move_joint: reached=%s timed_out=%s elapsed=%.2fs fb_samples=%d fb_max_gap=%.3fs final=%s",
        reached, timed_out, elapsed, samples, max_gap, final,
    )
    return MoveJoint_Response(
        accepted=True,
        reached=reached,
        timed_out=timed_out,
        elapsed_sec=round(elapsed, 3),
        final_positions=final,
        detail=detail,
    )


@service.mcp("robonix/service/arm7aix_control/move_pose")
async def move_pose(req: MovePose_Request) -> MovePose_Response:
    """Move the arm tool to a Cartesian pose target in the base_link frame.

    Position is metres (x, y, z); orientation is a quaternion in xyzw order
    (normalised by the primitive). The arm may start moving immediately. This
    call blocks until the tool pose is within pose_position_tolerance_m /
    pose_angle_tolerance_rad of the target (reached=true) or motion_timeout_sec
    elapses (timed_out=true). The primitive's planner rejects unreachable or
    limit-violating targets (see its log)."""
    values = [float(req.x), float(req.y), float(req.z),
              float(req.qx), float(req.qy), float(req.qz), float(req.qw)]
    if not _finite(values):
        return MovePose_Response(accepted=False, detail="pose contains NaN/Inf")
    qnorm = math.sqrt(sum(v * v for v in values[3:7]))
    if qnorm < 1e-6:
        return MovePose_Response(accepted=False, detail="quaternion norm is 0")
    target_q = [v / qnorm for v in values[3:7]]
    target = values[:3] + target_q

    joint_state, age = _cached_joint_state()
    try:
        _ensure_ros()
        _reset_fb_stats()
        Pose = _state["msgs"]["Pose"]
        msg = Pose()
        msg.position.x, msg.position.y, msg.position.z = values[0], values[1], values[2]
        msg.orientation.x, msg.orientation.y = target_q[0], target_q[1]
        msg.orientation.z, msg.orientation.w = target_q[2], target_q[3]
        published = _publish("pos_command", msg)
        if published:
            log.info("move_pose publish: target=%s", [round(v, 6) for v in target])
    except Exception as exc:  # noqa: BLE001
        log.exception("move_pose publish failed")
        return MovePose_Response(accepted=False, detail=f"publish failed: {exc}")

    before = _positions_from(joint_state)
    shown = (
        f"pos=({values[0]:.4f}, {values[1]:.4f}, {values[2]:.4f}) m "
        f"quat=({target_q[0]:.4f}, {target_q[1]:.4f}, {target_q[2]:.4f}, {target_q[3]:.4f})"
    )
    if not published:
        return MovePose_Response(
            accepted=True,
            final_positions=before,
            detail=f"DRY_RUN: Cartesian target {shown} not published",
        )

    timeout = _state["motion_timeout_sec"]
    if timeout <= 0:
        return MovePose_Response(
            accepted=True,
            final_positions=before,
            detail=f"Cartesian target {shown} published (motion_timeout_sec=0, not waiting for convergence)",
        )
    pose, pose_age = _cached_end_pose()
    if pose is None or pose_age > _state["feedback_stale_sec"]:
        return MovePose_Response(
            accepted=True,
            final_positions=before,
            detail=f"Cartesian target {shown} published; no fresh end-effector pose feedback, cannot confirm convergence",
        )

    reached, timed_out, elapsed, final = await _wait_pose_target(target, timeout)
    final = [round(v, 4) for v in final]
    if reached:
        detail = (
            f"reached in {elapsed:.2f}s: end-effector pose within "
            f"{_state['pose_position_tolerance_m']} m / {_state['pose_angle_tolerance_rad']} rad tolerance "
            f"; final={final}"
        )
    elif timed_out:
        detail = (
            f"timed out: not within tolerance after {timeout:.1f}s; final={final}. "
            "The target may have been rejected by the primitive (see rbnx-boot/logs/arm7aix_controller.log)"
        )
    else:
        detail = f"Cartesian target {shown} published; final={final}"
    samples, max_gap = _fb_stats()
    log.info(
        "move_pose: reached=%s timed_out=%s elapsed=%.2fs fb_samples=%d fb_max_gap=%.3fs",
        reached, timed_out, elapsed, samples, max_gap,
    )
    return MovePose_Response(
        accepted=True,
        reached=reached,
        timed_out=timed_out,
        elapsed_sec=round(elapsed, 3),
        final_positions=final,
        detail=detail,
    )


@service.mcp("robonix/service/arm7aix_control/enable_joints")
def enable_joints(req: EnableJoints_Request) -> EnableJoints_Response:
    """Enable all seven ARM7AIX drives in POS_VEL at their measured positions.

    This does not create a motion target, so the arm should not move (small
    position corrections during mode switch are possible). Motion commands also
    auto-enable the arm, so this is only needed for an explicit preparation
    step. The canonical enable RPC reports success only after measured
    confirmation; requests during motion are refused by the primitive."""
    if _state["dry_run"]:
        return EnableJoints_Response(accepted=True, detail="DRY_RUN: enable RPC not sent")
    try:
        confirmed, detail = _set_drive_state(True)
    except Exception as exc:  # noqa: BLE001
        log.exception("enable_joints RPC failed")
        return EnableJoints_Response(accepted=False, detail=f"enable RPC failed: {exc}")
    return EnableJoints_Response(accepted=confirmed, detail=detail)


@service.mcp("robonix/service/arm7aix_control/disable_joints")
def disable_joints(req: DisableJoints_Request) -> DisableJoints_Response:
    """Stop motion and disable all seven ARM7AIX drives.

    WARNING: holding torque is removed and the arm may fall — make sure the arm
    is mechanically supported before calling. This is NOT a hardware emergency
    stop; keep the physical E-stop available. The canonical enable RPC reports
    success only after measured confirmation."""
    if _state["dry_run"]:
        return DisableJoints_Response(accepted=True, detail="DRY_RUN: disable RPC not sent")
    try:
        confirmed, detail = _set_drive_state(False)
    except Exception as exc:  # noqa: BLE001
        log.exception("disable_joints RPC failed")
        return DisableJoints_Response(accepted=False, detail=f"disable RPC failed: {exc}")
    return DisableJoints_Response(accepted=confirmed, detail=detail)


@service.mcp("robonix/service/arm7aix_control/get_state")
def get_state(req: GetState_Request) -> GetState_Response:
    """Read the latest seven-axis joint feedback and tool pose from the arm primitive.

    Use this after move_joint / move_pose to check whether the arm reached the
    target, and before motion to see the current positions. valid=false means no
    fresh feedback arrived within feedback_stale_sec (the arm primitive may be
    unavailable or not publishing)."""
    with _state["cache_lock"]:
        joint_state = _state["joint_state"]
        joint_t = _state["joint_state_t"]
        end_pose = _state["end_pose"]
        pose_t = _state["end_pose_t"]

    if joint_state is None:
        return GetState_Response(
            valid=False,
            feedback_age_sec=float("inf"),
            detail="no joint feedback received yet; confirm arm7aix_controller is active and publishing /arm7aix/joint_states",
        )

    age = max(0.0, time.monotonic() - joint_t)
    stale = _state["feedback_stale_sec"]
    valid = age <= stale

    positions = [float(v) for v in joint_state.position][:JOINT_COUNT]
    velocities = [float(v) for v in joint_state.velocity][:JOINT_COUNT]
    efforts = [float(v) for v in joint_state.effort][:JOINT_COUNT]
    for bucket in (positions, velocities, efforts):
        bucket.extend([0.0] * (JOINT_COUNT - len(bucket)))

    resp = GetState_Response(
        positions=positions,
        velocities=velocities,
        efforts=efforts,
        valid=valid,
        feedback_age_sec=round(age, 3),
        detail=(
            f"joint feedback {'fresh' if valid else 'stale'} (age={age:.3f}s, stale>{stale}s)"
            + ("; no end-effector pose feedback" if end_pose is None else "")
        ),
    )
    if end_pose is not None:
        resp.x = float(end_pose.position.x)
        resp.y = float(end_pose.position.y)
        resp.z = float(end_pose.position.z)
        resp.qx = float(end_pose.orientation.x)
        resp.qy = float(end_pose.orientation.y)
        resp.qz = float(end_pose.orientation.z)
        resp.qw = float(end_pose.orientation.w)
        resp.detail += f"; end-effector pose age={time.monotonic() - pose_t:.3f}s"
    return resp


# ── Lifecycle ────────────────────────────────────────────────────────

@service.on_init
def init(cfg: dict):
    """REGISTERED -> INACTIVE: parse configuration without allocating heavy resources."""
    joint_names = cfg.get("joint_names", list(_state["joint_names"]))
    if not isinstance(joint_names, (list, tuple)) or len(joint_names) != JOINT_COUNT:
        return Err(f"joint_names requires {JOINT_COUNT} names, got {joint_names!r}")
    _state["joint_names"] = tuple(str(n) for n in joint_names)

    topics = dict(DEFAULT_TOPICS)
    topics.update({k: str(v) for k, v in (cfg.get("topics") or {}).items()})
    for k, v in topics.items():
        if not v.startswith("/"):
            return Err(f"topics.{k} must be an absolute ROS 2 topic name, got {v!r}")
    _state["topics"] = topics

    _state["dry_run"] = bool(cfg.get("dry_run", False))

    numeric = {
        "feedback_stale_sec": (0.0, False),
        "motion_timeout_sec": (0.0, True),
        "joint_tolerance_rad": (0.0, False),
        "pose_position_tolerance_m": (0.0, False),
        "pose_angle_tolerance_rad": (0.0, False),
    }
    for key, (minimum, allow_zero) in numeric.items():
        default = _state[key]
        try:
            value = float(cfg.get(key, default))
        except (TypeError, ValueError):
            return Err(f"{key} must be a number")
        if not math.isfinite(value) or value < minimum or (value == minimum and not allow_zero):
            op = ">=" if allow_zero else ">"
            return Err(f"{key} must be {op} 0")
        _state[key] = value

    log.info(
        "init ok: dry_run=%s joint_names=%s stale=%.2fs timeout=%.1fs",
        _state["dry_run"], list(_state["joint_names"]),
        _state["feedback_stale_sec"], _state["motion_timeout_sec"],
    )
    return Ok()


@service.on_activate
def activate():
    """INACTIVE -> ACTIVE: initialize the rclpy node and topic I/O."""
    try:
        _ensure_ros()
    except Exception as exc:  # noqa: BLE001
        # Do not block boot: registration and MCP tool declarations continue; tool calls retry and return a clear error.
        log.warning("activate: ROS 2 initialization failed (tool calls will retry): %s", exc)
    return Ok()


@service.on_deactivate
def deactivate():
    log.info("deactivate: keeping the ROS 2 node for reactivation")
    return Ok()


@service.on_shutdown
def shutdown():
    log.info("shutdown: releasing ROS 2 and RPC resources")
    for key in ("enable_grpc_channel", "enable_atlas_channel"):
        channel = _state.get(key)
        if channel is not None:
            try:
                channel.close()
            except Exception:  # noqa: BLE001
                pass
        _state[key] = None
    _state["enable_stub"] = None
    executor = _state.get("executor")
    node = _state.get("node")
    rclpy = _state.get("rclpy")
    if executor is not None:
        try:
            executor.shutdown()
        except Exception:  # noqa: BLE001
            pass
    if node is not None:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
    if rclpy is not None:
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    _state["ros_ready"] = False


if __name__ == "__main__":
    service.run()
