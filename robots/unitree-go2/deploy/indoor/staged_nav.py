"""Use Nav2's planner for previews and the navigation service for supervised goals."""

import json
import math
import os
import select
import sys
from threading import Event
from time import monotonic, time

from paths import home


def timeout_seconds(distance_m, speed_mps, via_count=0):
    """A finite per-run budget with room for turns, approaches and replanning."""
    if not math.isfinite(distance_m) or distance_m < 0:
        raise ValueError("Invalid planned distance")
    if not math.isfinite(speed_mps) or speed_mps <= 0:
        raise ValueError("Expected a positive finite speed")
    return max(90, math.ceil(45 + 12 * via_count + 1.6 * distance_m / speed_mps))


class EndSession(Exception):
    pass


class Chassis:
    def __init__(self, node, rclpy):
        from std_msgs.msg import String
        from std_srvs.srv import SetBool, Trigger

        self.node, self.rclpy = node, rclpy
        self.status = ""
        self.seen = 0.0
        self.subscription = node.create_subscription(
            String, "/go2_chassis/status", self.status_cb, 10
        )
        self.arm_client = node.create_client(SetBool, "/go2_chassis/arm")
        self.request_type = SetBool.Request
        self.classic_type = Trigger
        self.classic_client = None

    def status_cb(self, msg):
        self.status, self.seen = msg.data, monotonic()

    def ready(self):
        return bool(self.status) and self.arm_client.service_is_ready()

    def set_arm(self, enabled, tick):
        if not self.arm_client.service_is_ready():
            raise RuntimeError("Chassis arm service unavailable")
        request = self.request_type()
        request.data = enabled
        future = self.arm_client.call_async(request)
        end = monotonic() + 5
        while not future.done():
            if monotonic() >= end:
                raise TimeoutError("Chassis arm service did not answer")
            tick()
        answer = future.result()
        if not answer.success:
            raise RuntimeError(answer.message)
        return answer.message

    def prepare_classic(self, tick, log, *, release=None):
        """One explicit request at most, and only while the route owns the lock."""
        if self.classic_client is None:
            self.classic_client = self.node.create_client(
                self.classic_type, "/go2_chassis/arm/prepare_classic"
            )
        phase = "arrival" if release is not None else "start"
        expected = release
        requested = False
        started = monotonic()
        end = started + 2.0
        while monotonic() < end:
            tick()  # Stop, disconnect and map health still apply before a request.
            if monotonic() - self.seen > 1 or not self.status.startswith("DISARMED:"):
                raise RuntimeError("底盘状态已变化或过期，已放弃切换步态。")
            fields = dict(part.split("=", 1) for part in self.status.split("; ") if "=" in part)
            epoch = fields.get("classic_epoch")
            marker = fields.get("opaque_state_marker")
            if not epoch or not epoch.isdecimal() or marker not in ("100", "2010"):
                raise RuntimeError("未收到有效步态，已放弃切换。")
            if expected is None:
                expected = epoch
            if int(epoch) < int(expected):
                continue  # Status in flight before the disarm or mode response.
            if epoch != expected:
                raise RuntimeError("底盘已进入新的控制会话，已放弃切换步态。")
            if marker == "2010" and fields.get("classic_walk") == "ready":
                # On this Go2 the first disarmed report can still precede the
                # firmware reset. Require a later report before claiming retention.
                if release is not None and not requested and self.seen < started + 0.25:
                    continue
                log(
                    "classic_ready", phase=phase, requested=requested, marker=2010,
                    elapsed_s=round(monotonic() - started, 3),
                )
                return
            if (
                not requested
                and marker == "100"
                and fields.get("classic_walk") == "selectable"
                and self.classic_client.service_is_ready()
            ):
                # Don't interpose logging or a user callback between the stop
                # check and the request. The adapter also checks current state.
                future = self.classic_client.call_async(self.classic_type.Request())
                requested = True
                log("classic_request", phase=phase, marker=100)
                while not future.done():
                    if monotonic() >= end:
                        raise TimeoutError("经典步态请求未收到回执。")
                    tick()
                answer = future.result()
                if (
                    not answer.success or not answer.message.isdecimal()
                    or int(answer.message) != int(expected) + 1
                ):
                    raise RuntimeError("经典步态请求未确认。 " + answer.message)
                expected = answer.message
                log("classic_ack", phase=phase, epoch=expected)
        raise TimeoutError("未能确认静止状态下的经典步态 2010。")

    def check(self, expected):
        if monotonic() - self.seen > 1:
            raise RuntimeError("Chassis status is stale")
        if (
            not self.status.startswith(expected + ":")
            or "opaque_state_marker=2010;" not in self.status
        ):
            reason = self.status.partition(";")[0]
            if "classic marker lost" in reason:
                raise RuntimeError("行走中经典步态 2010 丢失，已请求停车并让出控制权。")
            if "SportModeState" in reason:
                raise RuntimeError("机器狗状态数据失效，已请求停车。")
            raise RuntimeError("Chassis guard or gait changed: " + reason)


class RPC:
    def __init__(self, stack):
        import grpc
        from robonix_api import ATLAS, Transport

        root = home() / "services"
        bindings = str(root / "robonix/services/navigation/rbnx-build/codegen/proto_gen")
        if bindings not in sys.path:
            sys.path.insert(0, bindings)
        import navigation_pb2 as pb
        import robonix_contracts_pb2_grpc as rpc

        self.pb = pb

        def stub(suffix, cls):
            ch = stack.enter_context(
                ATLAS.connect_capability(
                    consumer_id="indoor-supervised-navigation",
                    provider_id="nav2",
                    contract_id="robonix/service/navigation/" + suffix,
                    transport=Transport.GRPC,
                )
            )
            return cls(stack.enter_context(grpc.insecure_channel(ch.endpoint)))

        self.start = stub("navigate", rpc.RobonixServiceNavigationNavigateStub).Navigate
        self.read = stub(
            "navigate/status", rpc.RobonixServiceNavigationNavigateStatusStub
        ).GetNavigationStatus
        self.cancel = stub(
            "navigate/cancel", rpc.RobonixServiceNavigationNavigateCancelStub
        ).CancelNavigation
        self._speed = None
        self._speed_stub = lambda: stub(
            "get_speed_limit", rpc.RobonixServiceNavigationGetSpeedLimitStub
        ).GetNavigationSpeedLimit
        self.transport_error = grpc.RpcError
        # Resolve the extension only when needed. Older deployments still
        # support regular goals and cannot silently skip a requested via.
        self.through = lambda: stub(
            "navigate/through", rpc.RobonixServiceNavigationNavigateThroughStub
        ).NavigateThroughPoses

    @property
    def speed(self):
        if self._speed is None:
            self._speed = self._speed_stub()
        return self._speed


class Trial:
    def __init__(self, node, args, stream):
        import rclpy
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient

        self.node, self.args, self.stream = node, args, stream
        self.spin = lambda: rclpy.spin_once(node, timeout_sec=0.04)
        self.action_type = ComputePathToPose.Goal
        self.planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
        self.chassis = None if args.plan_only else Chassis(node, rclpy)
        self.stdin_fd = None
        self.buffer = b""
        self.stop = Event()
        self.reason = ""
        self.own_arm = self.armed = False
        self.rpc = None
        self.run_id = ""
        self.route_health = None
        self.pending_start = None
        self.number, self.planned = 0, None
        self.distance_m = 0.0
        self.via = []
        self.observe = None

    def log(self, event, **data):
        line = json.dumps(dict(time_unix_s=time(), event=event, **data), ensure_ascii=False)
        self.stream.write(line + "\n")
        self.stream.flush()
        if self.observe:
            self.observe(event, data)
        if event != "goal_status" or data.get("state") != "RUNNING":
            summary = {
                key: value for key, value in data.items() if key not in ("path_xy", "chassis")
            }
            print(event, json.dumps(summary, ensure_ascii=False), flush=True)

    def interrupt(self, reason):
        self.reason = reason
        self.stop.set()

    def poll_input(self):
        # No blocking readline thread left behind when the last goal completes.
        if self.stdin_fd is None or not select.select([self.stdin_fd], [], [], 0)[0]:
            return
        data = os.read(self.stdin_fd, 4096)
        if not data:
            self.interrupt("stdin closed")
            return
        *lines, self.buffer = (self.buffer + data).split(b"\n")
        if any(line.strip().lower() in (b"stop", b"quit") for line in lines):
            self.interrupt("operator stop")

    def tick(self):
        self.spin()
        self.poll_input()
        if self.stop.is_set():
            raise EndSession(self.reason)
        if self.armed:
            self.chassis.check("ARMED")
        if getattr(self, "route_health", None):
            self.route_health()

    def wait(self, future, limit):
        end = monotonic() + limit
        while not future.done():
            if monotonic() >= end:
                raise TimeoutError("Planner response timeout")
            self.tick()
        return future.result()

    def checked_rpc(self, operation, request, *, timeout, start=False):
        """Keep stop, chassis status and map checks active during a delayed gRPC response."""
        self.tick()
        pending = operation.future(request, timeout=timeout)
        if start:
            # If interrupted, disarm before waiting for the ID needed for cancellation.
            self.pending_start = pending
        try:
            while not pending.done():
                self.tick()
        except BaseException:
            if not start:
                pending.cancel()
            raise
        result = pending.result()
        if start:
            self.pending_start = None
        return result

    def plan(self, target, start=None):
        self.planned = None
        if not self.planner.server_is_ready():
            self.log("plan_refused", reason="planner action server unavailable")
            return
        goal = self.action_type()
        goal.use_start = start is not None
        if start is not None:
            goal.start.header.frame_id = "map"
            goal.start.header.stamp = self.node.get_clock().now().to_msg()
            x0, y0, h0 = start
            goal.start.pose.position.x, goal.start.pose.position.y = x0, y0
            goal.start.pose.orientation.z, goal.start.pose.orientation.w = (
                math.sin(h0 / 2),
                math.cos(h0 / 2),
            )
        goal.planner_id = "GridBased"
        goal.goal.header.frame_id = "map"
        goal.goal.header.stamp = self.node.get_clock().now().to_msg()
        x, y, yaw = target
        pose = goal.goal.pose
        pose.position.x, pose.position.y = x, y
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        handle = self.wait(self.planner.send_goal_async(goal), 5)
        if not handle.accepted:
            self.log("plan_refused", reason="planner rejected goal", goal=target)
            return
        try:
            result = self.wait(handle.get_result_async(), 10)
        except BaseException:
            handle.cancel_goal_async()
            raise
        path = [[p.pose.position.x, p.pose.position.y] for p in result.result.path.poses]
        if result.status != 4 or not path or result.result.path.header.frame_id != "map":
            self.log("plan_refused", status=result.status, goal=target)
            return
        self.number += 1
        self.planned = target
        self.distance_m = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        self.log(
            "plan",
            number=self.number,
            goal=target,
            length_m=self.distance_m,
            path_xy=path,
        )

    def budget(self, via_count):
        if self.args.leg_timeout is not None:
            return self.args.leg_timeout
        speed = 0.15  # Indoor profile's configured default if no live reading is available.
        try:
            result = self.checked_rpc(
                self.rpc.speed, self.rpc.pb.GetNavigationSpeedLimit_Request(), timeout=2
            )
        except self.rpc.transport_error as exc:
            self.log("speed_unavailable", reason=str(exc))
        else:
            if result.available and 0 < result.effective_linear_speed_mps < math.inf:
                speed = min(speed, result.effective_linear_speed_mps)
        seconds = timeout_seconds(self.distance_m, speed, via_count)
        self.log("budget", seconds=seconds, length_m=self.distance_m, speed_mps=speed)
        return seconds

    def fill_pose(self, goal, target):
        goal.header.frame_id = "map"
        now = self.node.get_clock().now().to_msg()
        goal.header.stamp.sec, goal.header.stamp.nanosec = now.sec, now.nanosec
        x, y, yaw = target
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

    def go(self, number, stack):
        if self.chassis is None or self.planned is None or number != self.number:
            self.log("go_refused", reason="plan-only session, expired plan or wrong number")
            return
        target, self.planned = self.planned, None
        if self.rpc is None:
            self.rpc = RPC(stack)
        state = self.checked_rpc(
            self.rpc.read, self.rpc.pb.GetNavigationStatus_Request(), timeout=2
        )
        if state.known and state.state not in ("SUCCEEDED", "FAILED", "CANCELED"):
            raise RuntimeError("Another navigation run is active: " + state.detail)
        via = getattr(self, "via", [])
        operation = self.rpc.through() if via else self.rpc.start
        seconds = self.budget(len(via))
        self.tick()
        if not self.armed:
            if "; classic_epoch=" in self.chassis.status:
                try:
                    self.chassis.prepare_classic(self.tick, self.log)
                except EndSession:
                    raise
                except Exception as err:
                    raise RuntimeError(
                        f"{err} 未下发行走目标。请核对现场，必要时用手柄恢复 2010 后重新下发。"
                    ) from err
                self.tick()
            self.chassis.check("DISARMED")
            self.own_arm = True  # An arm request can take effect even when its response is lost.
            self.log("arm", reply=self.chassis.set_arm(True, self.tick))
            end = monotonic() + 10
            while not self.chassis.status.startswith("ARMED:"):
                if monotonic() >= end or self.chassis.status.startswith("FAULT:"):
                    raise RuntimeError("Adapter did not reach ARMED: " + self.chassis.status)
                self.tick()
            self.chassis.check("ARMED")
            self.armed = True
        self.tick()
        if via:
            request = self.rpc.pb.NavigateThroughPoses_Request()
            for pose in [*via, target]:
                self.fill_pose(request.poses.add(), pose)
        else:
            request = self.rpc.pb.Navigate_Request()
            self.fill_pose(request.goal, target)
        self.log("goal_request", number=number, goal=target, via=via, timeout_s=seconds)
        reply = self.checked_rpc(operation, request, timeout=3, start=True)
        if not reply.accepted or not reply.run_id:
            raise RuntimeError("Nav2 did not accept the goal: " + reply.detail)
        self.run_id = reply.run_id
        self.log("goal_accepted", number=number, run_id=self.run_id)
        end = monotonic() + seconds
        next_poll = 0.0
        while monotonic() < end:
            self.tick()
            if monotonic() < next_poll:
                continue
            next_poll = monotonic() + 0.5
            res = self.checked_rpc(
                self.rpc.read,
                self.rpc.pb.GetNavigationStatus_Request(run_id=self.run_id),
                timeout=2,
            )
            self.log(
                "goal_status",
                number=number,
                run_id=self.run_id,
                state=res.state,
                detail=res.detail,
                chassis=self.chassis.status,
            )
            if not res.known:
                raise RuntimeError("Nav2 no longer recognizes this run")
            # Current status replies are keyed by the request; honor an echoed ID if provided.
            if getattr(res, "run_id", self.run_id) != self.run_id:
                raise RuntimeError("Mismatched navigation status")
            if res.state == "SUCCEEDED":
                self.run_id = ""
                return
            if res.state in ("FAILED", "CANCELED") and res.known:
                self.run_id = ""  # Terminal, no active goal remains.
            if res.state not in ("PENDING", "RUNNING"):
                raise RuntimeError("Nav2 goal ended: " + res.state)
        raise TimeoutError("Selected leg deadline elapsed")

    def cleanup(self, *, completed=False):
        errors = []
        release = None
        # Stop the chassis before RPC cleanup. Never disarm another owner's trial.
        if self.own_arm:
            try:
                reply = self.chassis.set_arm(False, self.spin)
                self.armed = False
                self.log("disarm", reply=reply)
                if completed and not self.run_id and getattr(self, "pending_start", None) is None:
                    _, sep, epoch = reply.rpartition("; classic_release=")
                    if sep and epoch.isdecimal():
                        release = epoch
                    elif "; classic_epoch=" in self.chassis.status and not self.stop.is_set():
                        self.log("classic_unconfirmed", phase="arrival", reason="no clean release")
            except Exception as err:
                errors.append("disarm: " + str(err))
        if getattr(self, "pending_start", None) is not None:
            # The original start RPC is bounded by its deadline. Never cancel a different run.
            try:
                reply = self.pending_start.result()
                if reply.accepted and reply.run_id:
                    self.run_id = reply.run_id
                    self.log("late_goal_accepted", run_id=self.run_id)
            except Exception as err:
                errors.append("late start status unknown: " + str(err))
            finally:
                self.pending_start = None
        if self.run_id:
            try:
                res = self.rpc.cancel(
                    self.rpc.pb.CancelNavigation_Request(run_id=self.run_id), timeout=3
                )
                self.log("cancel", run_id=self.run_id, accepted=res.accepted, detail=res.detail)
                if not res.accepted:
                    errors.append("cancel refused: " + res.detail)
            except Exception as err:
                errors.append("cancel: " + str(err))
        if self.own_arm:
            end = monotonic() + 2
            while not self.chassis.status.startswith("DISARMED:") and monotonic() < end:
                self.spin()
            if release is not None and not errors and not self.stop.is_set():
                try:
                    self.chassis.prepare_classic(self.tick, self.log, release=release)
                except EndSession:
                    self.log("classic_skipped", reason="operator stop or disconnect")
                except Exception as exc:
                    # The goal and stop succeeded. Report mode recovery separately.
                    self.log("classic_unconfirmed", phase="arrival", reason=str(exc))
            self.log("final_chassis", status=self.chassis.status)
            if self.chassis.status.startswith("FAULT:"):
                errors.append("底盘保护仍生效，请现场核对停车状态。")
            elif not self.chassis.status.startswith("DISARMED:"):
                errors.append("disarm could not be observed")
        return errors
