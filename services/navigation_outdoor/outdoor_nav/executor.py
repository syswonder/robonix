"""Reference-route execution, extracted from outdoorNav without road planning."""

import math
from bisect import bisect_left
import os
import threading
import time
import traceback

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import Image, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from unique_identifier_msgs.msg import UUID

from .http import ApiError, serve
from .core.guidance import RouteGuidance, arrived_at_checkpoint, leg_goal_tolerance
from .core.ranger_planning import plan_segments
from .core.rolling_goal import candidates as rolling_candidates, path_within_window, stops_before_guide
from .core.tasks import TaskStore, TERMINAL, ProgressBudget
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from pathlib import Path as FilePath
import json
from .configuration import load_runtime

LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def length(points):
    return sum(
        math.dist((a["x"], a["y"]), (b["x"], b["y"]))
        for a, b in zip(points, points[1:])
    )


def lateral_difference(a, b):
    """Maximum new-path distance to the old polyline, rather than old vertices."""
    if not b:
        return math.inf
    old = np.array([(p["x"], p["y"]) for p in b])
    starts, vectors = old[:-1], old[1:] - old[:-1]
    denom = np.maximum((vectors * vectors).sum(axis=1), 1e-12)
    distances = []
    for point in a[:: max(1, len(a) // 100)]:
        delta = np.array([point["x"], point["y"]]) - starts
        t = np.clip((delta * vectors).sum(axis=1) / denom, 0, 1)
        distances.append(
            np.sqrt(((delta - t[:, None] * vectors) ** 2).sum(axis=1)).min()
        )
    return max(distances, default=0)


class Executor(Node):
    # Runtime installs a Recorder; other executors keep recording disabled.
    recorder = None
    odom_twist = (0.0, 0.0)

    def mark(self, key):
        with self.state_lock:
            self.stats[key] = time.monotonic()

    def record_begin(self, task_id, state):
        if self.recorder is None:
            return
        try:
            self.recorder.start(
                {
                    "task_id": task_id,
                    "goal": state.get("goal"),
                    "map_id": state.get("map_id"),
                    "route_length_m": length(state.get("reference_path") or []),
                }
            )
        except Exception as error:  # Recording must never fail a task.
            self.get_logger().error(f"Recording did not start: {error}")

    def record_end(self, outcome, reason):
        if self.recorder is None:
            return
        try:
            self.recorder.stop(outcome, reason)
        except Exception as error:
            self.get_logger().error(f"Recording did not finish: {error}")

    def record_event(self, kind, **fields):
        """Append one timeline event; a no-op when no task is being recorded."""
        recorder = getattr(self, "recorder", None)
        if recorder is not None:
            recorder.event(kind, **fields)

    def on_clock(self, msg):
        value = msg.clock.sec + msg.clock.nanosec / 1e9
        with self.state_lock:
            if value != self.clock_value:
                self.clock_changed = time.monotonic()
            if self.clock_value is not None and value < self.clock_value:
                self.clock_rewound = True
                if self.owner:
                    self.tasks.update(
                        self.owner,
                        state="canceling",
                        cancel_requested=True,
                        reason="Simulation clock moved backward",
                    )
                self.stats.clear()
                self.stopping = True
                self.stop_failure = "Simulation clock moved backward; restart required"
            self.clock_value = value

    def on_global(self, msg):
        self.global_map = msg
        self.mark("global_map")

    def on_local(self, msg):
        self.local_map = msg
        self.mark("local_map")

    def costmap_snapshot(self, layer):
        from .http import ApiError
        from .core.costmap_view import grid_snapshot

        if layer not in ("local", "global"):
            raise ApiError(404, "Unknown costmap layer")
        with self.state_lock:
            message = self.local_map if layer == "local" else self.global_map
            received = self.stats.get(layer + "_map")
        if message is None or received is None:
            raise ApiError(503, "Waiting for " + layer + " costmap")
        frame = message.header.frame_id
        robot, path = None, []
        overlay_warnings = []
        def transform_fresh(transform):
            stamp = transform.header.stamp
            age = self.get_clock().now().nanoseconds/1e9-stamp.sec-stamp.nanosec/1e9
            return -.1 <= age < 3.
        try:
            transform = self.tf.lookup_transform(
                frame, self.base_frame, rclpy.time.Time()
            )
            if not transform_fresh(transform):
                raise ValueError('Robot transform is stale')
            t, q = transform.transform.translation, transform.transform.rotation
            robot = {
                "x": t.x,
                "y": t.y,
                "yaw": yaw(q),
                "age_s": max(
                    0.0,
                    self.get_clock().now().nanoseconds / 1e9
                    - transform.header.stamp.sec
                    - transform.header.stamp.nanosec / 1e9,
                ),
            }
        except Exception:
            overlay_warnings.append('robot_transform_unavailable')
        try:
            task = self.tasks.snapshot() or {}
            points = task.get("execution_path") or []
            if frame == "map":
                path = points
            elif points:
                transform = self.tf.lookup_transform(frame, "map", rclpy.time.Time())
                if not transform_fresh(transform):
                    raise ValueError('Path transform is stale')
                t, angle = (
                    transform.transform.translation,
                    yaw(transform.transform.rotation),
                )
                c, s = math.cos(angle), math.sin(angle)
                path = [
                    {
                        "x": t.x + c * p["x"] - s * p["y"],
                        "y": t.y + s * p["x"] + c * p["y"],
                    }
                    for p in points
                ]
        except Exception:
            path = []
            overlay_warnings.append('path_transform_unavailable')
        # Encode once per grid message, not once per viewer poll. No disk writes.
        map_from_frame = (
            {"x": 0.0, "y": 0.0, "yaw": 0.0, "age_s": 0.0} if frame == "map" else None
        )
        if map_from_frame is None:
            try:
                transform = self.tf.lookup_transform("map", frame, rclpy.time.Time())
                t = transform.transform.translation
                map_from_frame = {
                    "x": t.x,
                    "y": t.y,
                    "yaw": yaw(transform.transform.rotation),
                    "age_s": max(
                        0.0,
                        self.get_clock().now().nanoseconds / 1e9
                        - transform.header.stamp.sec
                        - transform.header.stamp.nanosec / 1e9,
                    ),
                }
            except Exception:
                pass
        cache = self.costmap_view_cache.get(layer)
        if cache is None or cache[0] is not message:
            cache = (message, grid_snapshot(message, 0.0, theme=layer))
            self.costmap_view_cache[layer] = cache
        source_age = self.get_clock().now().nanoseconds / 1e9 - cache[1]["stamp_s"]
        age = max(0.0, time.monotonic() - received, source_age)
        # Image, overlays and metadata use the grid's own frame (local is odom).
        return {
            **cache[1],
            "age_s": age,
            "stale": age >= 3.0,
            "robot": robot,
            "path": path,
            "map_from_frame": map_from_frame,
            "overlay_warnings": overlay_warnings,
        }

    def on_odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        t = msg.twist.twist
        if not -0.1 <= age < (
            self.config.get("localization_timeout_s", 3.0) if self.hardware else 1
        ) or not all(math.isfinite(v) for v in (t.linear.x, t.linear.y, t.angular.z)):
            return
        self.velocity = (math.hypot(t.linear.x, t.linear.y), abs(t.angular.z))
        self.velocity_at = time.monotonic() - max(0, age)
        self.odom_twist = (t.linear.x, t.angular.z)

    def on_command(self, msg):
        self.raw_command, self.raw_received = msg, time.monotonic()

    def poll_lifecycle(self):
        for name, client in self.lifecycle_clients.items():
            if name in self.lifecycle_pending or not client.service_is_ready():
                continue
            self.lifecycle_pending.add(name)
            future = client.call_async(GetState.Request())

            def done(future, name=name):
                self.lifecycle_pending.discard(name)
                try:
                    self.lifecycle[name] = (
                        future.result().current_state.id == 3,
                        time.monotonic(),
                    )
                except Exception:
                    self.lifecycle[name] = (False, time.monotonic())

            future.add_done_callback(done)

    def pose(self):
        try:
            transform = self.tf.lookup_transform(
                "map", self.base_frame, rclpy.time.Time()
            )
        except Exception:
            return None
        t, q = transform.transform.translation, transform.transform.rotation
        stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        if age < -0.1:
            return None
        return {
            "frame_id": "map",
            "x": t.x,
            "y": t.y,
            "yaw": yaw(q),
            "stamp_s": stamp,
            "age_s": max(0, age),
        }

    def on_accepted(self, handle):
        task_id = bytes(handle.goal_id.uuid).hex()
        try:
            self.tasks.snapshot(task_id, include_paths=False)
        except KeyError:
            p = handle.request.pose.pose.position
            self.tasks.submit({"x": p.x, "y": p.y}, task_id=task_id)
        self.handles[task_id] = handle
        self.requests.setdefault(task_id, None)
        handle.execute()

    def on_cancel(self, handle):
        self.tasks.cancel(bytes(handle.goal_id.uuid).hex())
        return CancelResponse.ACCEPT

    def dispatch(self):
        with self.tasks.lock:
            for task_id, task in self.tasks.tasks.items():
                if task.state == "canceling" and task_id not in self.requests:
                    self.tasks.update(
                        task_id, state="canceled", reason="Canceled before dispatch"
                    )
        current = self.tasks.snapshot(include_paths=False)
        if (
            current
            and current["state"] == "accepted"
            and current["task_id"] not in self.requests
        ):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = (
                current["goal"]["x"],
                current["goal"]["y"],
            )
            goal.pose.pose.orientation.w = 1.0
            uid = UUID(uuid=list(bytes.fromhex(current["task_id"])))
            future = self.navigate_client.send_goal_async(goal, goal_uuid=uid)
            self.requests[current["task_id"]] = future

            def sent(future, task_id=current["task_id"]):
                try:
                    if not future.result().accepted:
                        self.tasks.update(
                            task_id,
                            state="failed",
                            reason="Navigation action rejected the goal",
                        )
                except Exception as error:
                    self.tasks.update(task_id, state="failed", reason=str(error))

            future.add_done_callback(sent)
        for task_id, handle in list(self.handles.items()):
            try:
                state = self.tasks.snapshot(task_id, include_paths=False)
            except KeyError:
                self.handles.pop(task_id, None)
                continue
            if (
                state["cancel_requested"]
                and state["state"] not in TERMINAL
                and task_id not in self.cancel_sent
            ):
                request = CancelGoal.Request()
                request.goal_info.goal_id = handle.goal_id
                self.cancel_client.call_async(request)
                self.cancel_sent.add(task_id)

    def motion_allowed(self, task):
        return True

    def controller_id(self):
        return "FollowPath"

    def safety_tick(self):
        override = getattr(self, "align_override", None)
        state = (
            self.tasks.snapshot(self.owner, include_paths=False) if self.owner else None
        )
        safe = (
            not self.stopping
            and state
            and not state["cancel_requested"]
            and state["state"] in ("navigating", "replanning")
            and self.status(False)["ready"]
            and self.motion_allowed(state)
            and time.monotonic() - (getattr(self, "align_received", 0.) if override is not None else self.raw_received)
            < (self.config["command_timeout_s"] if self.hardware else 0.5)
        )
        command = override if override is not None else self.raw_command
        # Suppress small steering corrections while translating, not the slow
        # in-place turns needed after a stair exit. Boundary alignment also has
        # its own override and must not be filtered here.
        if override is None:
            deadband = self.config.get("nav2_angular_deadband_rps", 0.0)
            if (deadband > 0.0 and abs(command.linear.x) >= 0.05
                    and abs(command.angular.z) < deadband):
                filtered = Twist()
                filtered.linear.x, filtered.linear.y, filtered.linear.z = (
                    command.linear.x, command.linear.y, command.linear.z)
                filtered.angular.x, filtered.angular.y = (
                    command.angular.x, command.angular.y)
                command = filtered
        if safe and hasattr(self, "speed_limit"):
            terrain = "stairs" if self.controller_id() == "StairsFollowPath" else "flat"
            limit = self.speed_limit.values[terrain]
            if command.linear.x > limit and math.isfinite(command.linear.x):
                capped = Twist()
                capped.linear.x = limit
                capped.angular.z = command.angular.z
                command = capped
        self.command_pub.publish(command if safe else Twist())

    def path_obstruction(self, points, position):
        """Where the committed path meets an inflated costmap cell, if it does."""
        if not points or self.global_map is None:
            return None
        message = self.global_map
        meta = message.info
        closest = min(
            range(len(points)),
            key=lambda i: math.hypot(
                points[i]["x"] - position["x"], points[i]["y"] - position["y"]
            ),
        )
        for point in points[closest:]:
            offset = math.hypot(point["x"] - position["x"], point["y"] - position["y"])
            if offset > 8:
                break
            col = int(
                math.floor((point["x"] - meta.origin.position.x) / meta.resolution)
            )
            row = int(
                math.floor((point["y"] - meta.origin.position.y) / meta.resolution)
            )
            if 0 <= row < meta.height and 0 <= col < meta.width:
                cost = message.data[row * meta.width + col]
                if cost >= 70:
                    return {
                        "x": point["x"],
                        "y": point["y"],
                        "ahead_m": offset,
                        "cost": int(cost),
                    }
        return None

    def path_obstructed(self, points, position):
        return self.path_obstruction(points, position) is not None

    async def align_to_heading(self, target, task_id):
        """Hold zero translation until aligned; cancellation and readiness still gate output."""
        revision = getattr(self, 'handled_route_revision', 0)
        tolerance = self.config.get("align_yaw_tolerance_rad", math.radians(10))
        min_w = self.config.get("min_angular_speed_rps", 0.0)
        max_w = self.config.get("max_angular_speed_rps", 0.4)
        self.stopping = True
        self.align_override = None
        self.command_pub.publish(Twist())
        try:
            while True:
                self.stopping = True
                if self.interrupted(task_id):
                    raise InterruptedError("Task canceled while aligning")
                position = await self.wait_for_ready_pose(task_id)
                if revision != getattr(self, 'handled_route_revision', 0):
                    return False
                diff = math.atan2(math.sin(target-position['yaw']), math.cos(target-position['yaw']))
                if abs(diff) <= tolerance:
                    return
                twist = Twist()
                twist.angular.z = math.copysign(max(min_w,min(max_w,abs(diff)*1.5)),diff)
                self.tasks.update(task_id, state="navigating", reason="Turning in place to align with the next route segment")
                self.active_controller = self.controller_id()
                self.align_received = time.monotonic()
                self.align_override = twist
                self.stopping = False
                await self.pause(0.05)
        finally:
            self.stopping = True
            self.align_override = None
            self.command_pub.publish(Twist())


    async def pause(self, seconds=0.05):
        future = Future()

        def finish():
            timer.cancel()
            if not future.done():
                future.set_result(None)

        timer = self.create_timer(
            seconds, finish, clock=self.steady, callback_group=self.group
        )
        try:
            await future
        finally:
            self.destroy_timer(timer)

    def interrupted(self, task_id):
        try:
            state = self.tasks.snapshot(task_id, include_paths=False)
            return state["cancel_requested"] or state["state"] in TERMINAL
        except KeyError:
            return True

    async def wait_for_ready_pose(self, task_id):
        """Pause the task briefly; never keep sending motion during lost feedback."""
        timeout = getattr(self, "config", {}).get("navigation_recovery_timeout_s", 5.0)
        deadline = time.monotonic() + timeout
        was_stopping = self.stopping
        while True:
            if self.interrupted(task_id):
                raise InterruptedError("Task canceled or superseded")
            status = self.status(False)
            position = self.pose()
            if (
                status["ready"]
                and position is not None
                and all(math.isfinite(position[k]) for k in ("x", "y", "yaw"))
                and 0
                <= position.get("age_s", math.inf)
                < getattr(self, "config", {}).get("pose_timeout_s", 3.0)
            ):
                self.stopping = was_stopping
                return position
            self.stopping = True
            self.command_pub.publish(Twist())
            health = status.get("health", {})
            if getattr(self, "clock_rewound", False) or any(
                health.get(key) is False
                for key in (
                    "exclusive_owners",
                    "motion_enabled",
                    "production_mode",
                    "service_active",
                )
            ):
                raise RuntimeError(
                    "Navigation disabled or ownership/clock conflict; stopped"
                )
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "Navigation recovery timed out after %.1f s (%s); stopped"
                    % (timeout, ", ".join(status.get("not_ready_reasons", [])))
                )
            await self.pause(0.1)

    async def result(self, future, task_id, timeout=10):
        began = time.monotonic()
        while not future.done():
            if self.interrupted(task_id):
                raise InterruptedError("Task canceled or superseded")
            if not self.status(False)["ready"]:
                paused = time.monotonic()
                await self.wait_for_ready_pose(task_id)
                began += time.monotonic()-paused
            if future.done():
                break
            if time.monotonic() - began > timeout:
                raise RuntimeError("Nav2 action timed out")
            await self.pause()
        if self.interrupted(task_id):
            raise InterruptedError("Task canceled or superseded")
        return future.result()

    async def confirm_stop(self):
        self.stopping = True
        deadline, stable = time.monotonic() + 15, None
        while time.monotonic() < deadline:
            now = time.monotonic()
            stopped = (
                time.monotonic() - self.velocity_at
                < (self.config.get("localization_timeout_s", 3.0) if self.hardware else 1)
                and self.velocity[0]
                <= (
                    self.config.get("stopped_linear_mps", 0.01)
                    if self.hardware
                    else 0.01
                )
                and self.velocity[1]
                <= (
                    self.config.get("stopped_angular_rps", 0.01)
                    if self.hardware
                    else 0.01
                )
            )
            stable = (now if stable is None else stable) if stopped else None
            if stable is not None and now - stable >= (
                self.config.get("stop_hold_s", 1.0) if self.hardware else 1.0
            ):
                return True
            await self.pause()
        return False

    async def release_controller(self, requests, results):
        """Reuse original result futures, canceling only goals still in flight.

        Humble's get_result_async() sends a NEW service request on every call.
        Requerying every old, preempted goal at arrival can exhaust the shared
        cleanup deadline even though those goals already returned terminal results.
        """
        deadline = time.monotonic() + 5
        for pending in requests:
            while not pending.done() and time.monotonic() < deadline:
                await self.pause()
            if not pending.done():
                return False
            try:
                follower = pending.result()
                if not follower.accepted:
                    continue
                result = results.get(pending)
                if result is None:
                    # An acceptance may arrive after execute() was interrupted.
                    result = follower.get_result_async()
                    results[pending] = result
                if not result.done():
                    follower.cancel_goal_async()
                    while not result.done() and time.monotonic() < deadline:
                        await self.pause()
                if not result.done() or result.result().status not in (
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED,
                ):
                    return False
            except Exception:
                return False
        return True

    async def use_goal_tolerance(self, tolerance, task_id):
        """Apply the tolerance this leg needs; the follower reads it per goal."""
        if getattr(self, "leg_goal_tolerance_used", None) == tolerance:
            return
        if not self.controller_parameters.service_is_ready():
            raise RuntimeError("Controller parameter service is unavailable")
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter("goal_checker.xy_goal_tolerance", value=float(tolerance)).to_parameter_msg()
        ]
        result = await self.result(self.controller_parameters.call_async(request), task_id)
        if not result.result.successful:
            raise RuntimeError("Controller rejected the leg goal tolerance")
        self.leg_goal_tolerance_used = tolerance

    async def guided_path(self, guidance, window, position, task_id):
        return await self.plan_guided_window(guidance, window, position, task_id)

    async def plan_guided_window(self, guidance, window, position, task_id):
        """Share the NavFn action and cancellation handling across both route policies."""
        if not window:
            return None

        async def plan_leg(start, point, heading, temporary=False):
            request = ComputePathToPose.Goal()
            request.goal.header.frame_id = 'map'
            request.goal.header.stamp = self.get_clock().now().to_msg()
            request.goal.pose.position.x = point['x']
            request.goal.pose.position.y = point['y']
            request.goal.pose.orientation.z = math.sin(heading/2)
            request.goal.pose.orientation.w = math.cos(heading/2)
            request.use_start = True
            request.start.header = request.goal.header
            request.start.pose.position.x = start['x']
            request.start.pose.position.y = start['y']
            request.start.pose.orientation.w = 1.
            planner = await self.result(self.path_client.send_goal_async(request), task_id)
            if not planner.accepted:
                raise RuntimeError("Planner rejected the goal")
            try:
                result = await self.result(planner.get_result_async(), task_id)
            except Exception:
                planner.cancel_goal_async()
                raise
            path = result.result.path
            leg = path.poses
            if self.hardware and guidance.final_leg and not temporary and len(leg) == 1:
                leg = [request.start, *leg]
            usable = (result.status == GoalStatus.STATUS_SUCCEEDED and len(leg) >= 2
                      and path.header.frame_id == 'map')
            if not usable:
                return None, result.status
            path.poses = leg
            path.header = request.goal.header
            return path, result.status

        if guidance.segmented:
            return await plan_segments(self, guidance, window, position, plan_leg)

        index = window[0]
        reference = guidance.points[index]
        required = index in guidance.checkpoints or index == len(guidance.points)-1
        previous = guidance.points[max(0, index-1)]
        now_s = self.get_clock().now().nanoseconds / 1e9
        grid = self.global_map
        choices = rolling_candidates(grid, position, reference, previous,
            self.config.get('footprint_radius_m', .6), now_s,
            allow_unknown=getattr(self, 'planner_allow_unknown', True), required=required,
            guidance=guidance, target_index=index, progress_index=guidance.index)
        self.planner_failure = f"No reachable goal inside the costmap for guide {index}"
        boundary = min((i for i in guidance.checkpoints if i > index), default=len(guidance.points)-1)
        for point, temporary in choices:
            dx, dy = reference['x']-position['x'], reference['y']-position['y']
            heading = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else 0.
            path, status = await plan_leg(position, point, heading, temporary)
            usable = path is not None
            allowance = self.config.get('planner_tolerance_m', .2)+.05
            if index in guidance.checkpoints:
                allowance = max(allowance, guidance.checkpoint_tolerance/2)
            if usable:
                leg = path.poses
                end = leg[-1].pose.position
                usable = (math.hypot(end.x-point['x'], end.y-point['y']) <= allowance
                    and stops_before_guide(leg, previous, reference,
                        guidance.checkpoint_tolerance if index in guidance.checkpoints else .6,
                        None if required else 2.5,
                        guidance=guidance, target_index=index, start_index=guidance.index))
                if usable and not required and (guidance.points.remaining_length(index)
                        - guidance.points.remaining_length(boundary) <= 2.5):
                    usable = stops_before_guide(
                        leg, guidance.points[max(0, boundary-1)],
                        guidance.points[boundary], 0.,
                        guidance=guidance, target_index=boundary, start_index=guidance.index)
                if not guidance.final_leg or temporary:
                    minimum = .05 if index in guidance.checkpoints else min(
                        self.config.get('controller_goal_tolerance_m', .5),
                        math.hypot(point['x']-position['x'], point['y']-position['y'])/2)
                    usable = usable and math.hypot(end.x-position['x'], end.y-position['y']) > minimum
            # A rolling window moving under a valid map-frame path is normal;
            # reject only stale snapshots, geometry changes or points now outside.
            live = self.global_map
            if usable:
                stamp = live.header.stamp
                age = self.get_clock().now().nanoseconds/1e9-(stamp.sec+stamp.nanosec/1e9)
                before, after = grid.info, live.info
                same_shape = (before.width == after.width and before.height == after.height
                    and before.resolution == after.resolution)
                snapshot_stamp = grid.header.stamp
                snapshot_age = self.get_clock().now().nanoseconds/1e9-(snapshot_stamp.sec+snapshot_stamp.nanosec/1e9)
                if not (-.1 <= age < 3. and -.1 <= snapshot_age < 3. and same_shape
                        and path_within_window(leg, live)):
                    self.planner_failure = "Costmap window changed while planning"
                    return None
            if not usable:
                self.planner_failure = f"No advancing path to guide {index}; planner status {status}"
                continue
            if (not temporary and index == guidance.index
                    and index not in guidance.checkpoints and not guidance.final_leg):
                guidance.adjusted[index] = {'x':end.x, 'y':end.y}
            for a, b in zip(leg, leg[1:]):
                heading = math.atan2(b.pose.position.y-a.pose.position.y,
                                     b.pose.position.x-a.pose.position.x)
                a.pose.orientation.z, a.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
            self.planner_failure = None
            return path
        return None

    async def execute(self, handle):
        task_id = bytes(handle.goal_id.uuid).hex()
        follow_requests, follow_results = [], {}
        outcome, reason = "failed", None
        stop_confirmed, completion_pose = False, None
        try:
            # A successor cannot command while its predecessor is stopping.
            while True:
                if self.stop_failure:
                    raise RuntimeError(self.stop_failure)
                if self.interrupted(task_id):
                    raise InterruptedError("Task canceled before execution")
                with self.state_lock:
                    if self.owner is None:
                        self.owner = task_id
                        self.stopping = True
                        break
                await self.pause()
            state = self.tasks.snapshot(task_id, include_paths=True)
            if self.interrupted(task_id):
                raise InterruptedError("Task canceled before planning")
            self.record_begin(task_id, state)
            self.execution_progress = dict(task_id=task_id, phase="planning", path=[],
                                           waiting_since=None, updated_at=None,
                                           update_reason=None, update_count=0)
            self.navigation_logged = None
            self.active_follow_requests, self.active_follow_results = follow_requests, follow_results
            from .core.guidance import gait_boundary_points
            guidance = RouteGuidance(state['reference_path'], self.pose() or state['reference_path'][0], state['goal'],
                checkpoints=gait_boundary_points(state['reference_path'],state.get('intervals',[])),
                checkpoint_tolerance=self.config.get('gait_boundary_tolerance_m',.25),
                segmented=self.runtime.get('ranger_segments', False) and not state.get('intervals'),
                lookahead_min_m=self.config['flat_lookahead_min_m'],
                lookahead_max_m=self.config['flat_lookahead_max_m'],
                cut_tolerance_m=self.config['flat_cut_tolerance_m'])
            self.route_guidance = guidance
            self.handled_route_revision = 0
            self.tasks.update(task_id, state="planning")
            position = await self.wait_for_ready_pose(task_id)
            # Preview and execution use exactly the same road-preference policy.
            route = {"reference_path": state["reference_path"], "goal": state["goal"]}
            await self.prepare_route(route, task_id)
            tolerance = state.get("arrival_tolerance_m") or self.arrival_tolerance
            goal_point = state["goal"]
            position = await self.wait_for_ready_pose(task_id)
            self.tasks.update(task_id, reference_path=route["reference_path"])
            current_points, follow_result = [], None
            blocked_since, recovery_reset = None, False
            sent_window = None
            last_plan, last_send = -math.inf, -math.inf
            policy = self.config if self.hardware else {}
            budget = ProgressBudget(
                planner_patience_s=policy.get("planner_patience_s", 0.0),
                controller_patience_s=policy.get("controller_patience_s", 20.0),
            )
            started_sim = self.get_clock().now().nanoseconds / 1e9
            controller_used = None
            recovery_used = (getattr(self, "handled_recovery", 0), getattr(self, "handled_epoch", None), getattr(self, "handled_route_revision", 0))
            while True:
                if self.interrupted(task_id):
                    raise InterruptedError("Task canceled or superseded")
                position = await self.wait_for_ready_pose(task_id)
                recovery = (getattr(self, "handled_recovery", 0), getattr(self, "handled_epoch", None), getattr(self, "handled_route_revision", 0))
                if recovery != recovery_used:
                    current_points, follow_result, sent_window = [], None, None
                    self.execution_progress['path'] = []
                    recovery_reset = True
                    # Keep ordered progress when localization correction invalidates the controller path.
                    budget = ProgressBudget(planner_patience_s=policy.get("planner_patience_s", 0.0),
                                            controller_patience_s=policy.get("controller_patience_s", 20.0))
                    recovery_used = recovery
                schedule = getattr(self, 'gait_schedule', None)
                if schedule is not None:
                    guidance.sync_route(schedule.route)
                controller_id = self.controller_id()
                window = guidance.window(position, sparse=controller_id != 'StairsFollowPath')
                boundary = guidance.pending_boundary()
                if (boundary is not None and guidance.index == boundary
                        and (math.dist((position['x'],position['y']),
                                       (guidance.points[boundary]['x'],guidance.points[boundary]['y'])) <= guidance.checkpoint_tolerance
                             or (guidance.matched_station is not None and guidance.matched_station >=
                                 guidance.source_stations[guidance.points.indices.index(boundary)])
                             or arrived_at_checkpoint(position, guidance.target(boundary-1),
                                                      guidance.points[boundary], guidance.checkpoint_tolerance))):
                    self.stopping = True
                    self.execution_progress['phase'] = 'aligning'
                    self.tasks.update(task_id, reason="Reached gait change point; stopping to align with the next route segment")
                    if not await self.release_controller(follow_requests,follow_results) or not await self.confirm_stop():
                        raise RuntimeError("Cannot confirm stop before gait boundary alignment")
                    with self.state_lock:
                        if guidance.pending_boundary() != boundary:
                            continue
                        guidance.begin_alignment(boundary)
                    # wait_for_ready_pose inside alignment requires confirmed flat feedback.
                    if await self.align_to_heading(guidance.boundary_headings[boundary],task_id) is False:
                        continue
                    if not await self.confirm_stop():
                        raise RuntimeError("Cannot confirm stop after gait boundary alignment")
                    stopped = await self.wait_for_ready_pose(task_id)
                    if guidance.aligning_boundary != boundary:
                        continue
                    # A delayed chassis may coast past the target during braking.
                    error = guidance.boundary_headings[boundary] - stopped['yaw']
                    if abs(math.atan2(math.sin(error), math.cos(error))) > self.config['align_yaw_tolerance_rad']:
                        continue
                    with self.state_lock:
                        if self.interrupted(task_id):
                            raise InterruptedError("Task canceled before gait switch")
                        if guidance.aligning_boundary != boundary:
                            continue
                        guidance.complete_boundary(boundary)
                    self.execution_progress['phase'] = 'planning'
                    current_points, follow_result, sent_window, controller_used = [], None, None, None
                    # Rotation is intentional stationary time, not a controller stall.
                    budget = ProgressBudget(planner_patience_s=policy.get('planner_patience_s',0.),
                                            controller_patience_s=policy.get('controller_patience_s',20.))
                    self.tasks.update(task_id, state="planning", reason=None)
                    continue
                if controller_used is not None and controller_id != controller_used:
                    self.stopping = True
                    if not await self.release_controller(follow_requests, follow_results):
                        raise RuntimeError("Cannot release controller at gait boundary")
                    current_points, follow_result, sent_window = [], None, None
                controller_used = controller_id
                now = self.get_clock().now().nanoseconds / 1e9
                budget.moved(position["x"], position["y"], now)
                leg_tolerance = leg_goal_tolerance(
                    bool(window) and window[-1] in guidance.checkpoints,
                    getattr(self, "effective_goal_tolerance", self.config["controller_goal_tolerance_m"]),
                    self.config.get("gait_boundary_tolerance_m", .25),
                )
                guidance_changed = window != sent_window
                remaining = math.dist(
                    (position["x"], position["y"]), (goal_point["x"], goal_point["y"])
                )
                route_remaining = guidance.remaining_length(position)
                self.tasks.update(task_id, distance_remaining_m=route_remaining)
                feedback = NavigateToPose.Feedback()
                feedback.current_pose.header.frame_id = "map"
                feedback.current_pose.header.stamp = self.get_clock().now().to_msg()
                (
                    feedback.current_pose.pose.position.x,
                    feedback.current_pose.pose.position.y,
                ) = position["x"], position["y"]
                (
                    feedback.current_pose.pose.orientation.z,
                    feedback.current_pose.pose.orientation.w,
                ) = math.sin(position["yaw"] / 2), math.cos(position["yaw"] / 2)
                feedback.distance_remaining = route_remaining
                handle.publish_feedback(feedback)
                # Task arrival is not the controller's tight per-window goal.
                # Require ordered route distance too, so a nearby goal across a
                # U-shaped road cannot shortcut unvisited bends. Cancel/release
                # FollowPath and verify measured stop before success below.
                if (
                    remaining <= tolerance
                    and not any(i >= guidance.index for i in guidance.checkpoints)
                    and route_remaining <= tolerance
                    and self.arrival_heading_ok(position, goal_point)
                ):
                    self.stopping = True
                    if not await self.release_controller(
                        follow_requests, follow_results
                    ):
                        raise RuntimeError("Could not release controller at arrival")
                    if not await self.confirm_stop():
                        raise RuntimeError("Could not confirm robot stop at arrival")
                    if self.hardware:
                        await self.wait_for_arrival_confirmation(task_id)
                    if self.interrupted(task_id):
                        raise InterruptedError("Task canceled while stopping")
                    if not self.status(False)["ready"]:
                        raise RuntimeError("Localization or sensors lost at arrival")
                    stopped_pose = await self.wait_for_ready_pose(task_id)
                    if self.hardware and (getattr(self, "handled_recovery", 0), getattr(self, "handled_epoch", None), getattr(self, "handled_route_revision", 0)) != recovery_used:
                        continue
                    remaining = math.dist(
                        (stopped_pose["x"], stopped_pose["y"]),
                        (goal_point["x"], goal_point["y"]),
                    )
                    self.tasks.update(task_id, distance_remaining_m=remaining)
                    if remaining <= tolerance and self.arrival_heading_ok(
                        stopped_pose, goal_point
                    ):
                        outcome, stop_confirmed = "succeeded", True
                        completion_pose = stopped_pose
                        break
                    # The estimate can move while braking. Resume planning rather
                    # than reporting arrival outside the unchanged tolerance.
                    current_points, follow_result = [], None
                    if self.hardware:
                        continue
                if now - started_sim > 1800:
                    raise RuntimeError(
                        "Navigation exceeded the 1800 simulation-second task limit"
                    )
                if follow_result is not None and follow_result.done():
                    ended = follow_result.result().status
                    current_points, follow_result = [], None
                    self.execution_progress['path'] = []
                    self.tasks.update(task_id, execution_path=[])
                    # Only the CURRENT action can spend the failure budget. Old
                    # preempted futures are deliberately not polled. Reaching a
                    # temporary horizon is not a controller failure either.
                    if (
                        ended != GoalStatus.STATUS_SUCCEEDED
                        and not budget.controller_ended(now)
                    ):
                        raise RuntimeError(
                            "Controller could not make progress on this road"
                        )
                if not current_points or guidance_changed or now - last_plan >= 1.0:
                    last_plan = now
                    path = await self.guided_path(guidance, window, position, task_id)
                    points = (
                        [
                            {"x": p.pose.position.x, "y": p.pose.position.y}
                            for p in path.poses
                        ]
                        if path is not None
                        else []
                    )
                    if len(points) < 2:
                        if not budget.planned(False, now):
                            raise RuntimeError(
                                "No traversable path in the sensor costmap: " + getattr(self, "planner_failure", "planner returned no path")
                            )
                        self.stopping = True
                        if not await self.release_controller(
                            follow_requests, follow_results
                        ):
                            raise RuntimeError(
                                "Cannot release controller while waiting for a path"
                            )
                        if blocked_since is None:
                            blocked_since = now
                            self.execution_progress['waiting_since'] = time.monotonic()
                            self.record_event(
                                "blocked",
                                reason=getattr(self, "planner_failure", None)
                                or "planner returned no path",
                                attempts=budget.planner_failures,
                                pose={k: position.get(k) for k in ("x", "y", "yaw")},
                            )
                        current_points, follow_result = [], None
                        self.execution_progress['path'] = []
                        self.tasks.update(
                            task_id,
                            state="planning",
                            execution_path=[],
                            reason="No feasible path available; stopping to wait and replan: " + getattr(self, "planner_failure", "planner returned no path"),
                        )
                        await self.pause(0.5)
                        continue
                    budget.planned(True, now)
                    if blocked_since is not None:
                        self.record_event(
                            "unblocked",
                            waited_s=round(now - blocked_since, 2),
                            pose={k: position.get(k) for k in ("x", "y", "yaw")},
                        )
                        blocked_since = None
                        self.execution_progress['waiting_since'] = None
                    obstruction = (
                        self.path_obstruction(current_points, position)
                        if current_points and controller_id != 'StairsFollowPath'
                        else None
                    )
                    if (
                        not guidance_changed
                        and current_points
                        and follow_result
                        and not follow_result.done()
                    ):
                        if obstruction is None and (
                            now - last_send < 6
                            or (
                                lateral_difference(points, current_points) < 0.45
                                and abs(length(points) - length(current_points)) < 1.2
                            )
                        ):
                            await self.pause(0.1)
                            continue
                    replaced = bool(current_points)
                    old_path_m = length(current_points)
                    lateral_m = lateral_difference(points, current_points) if current_points else None
                    trigger = (
                        "obstacle" if obstruction is not None else
                        "recovery" if recovery_reset else
                        "guidance" if guidance_changed else
                        "periodic"
                    )
                    self.tasks.update(
                        task_id, state="replanning" if current_points else "planning"
                    )
                    await self.use_goal_tolerance(leg_tolerance, task_id)
                    command = FollowPath.Goal()
                    command.path = path
                    command.controller_id = controller_id
                    command.goal_checker_id = "goal_checker"
                    if self.hardware and (self.geo.get("fusion") or {}).get("recovery_id", 0) != getattr(self, "handled_recovery", 0):
                        continue
                    if getattr(self, 'handled_route_revision', 0) != recovery_used[-1]:
                        continue
                    pending = self.follow_client.send_goal_async(command)
                    follow_requests.append(pending)

                    def accepted(future):
                        # Even a response arriving after cancellation must be stopped.
                        try:
                            follower = future.result()
                            if self.interrupted(task_id) and follower.accepted:
                                follower.cancel_goal_async()
                        except Exception:
                            pass

                    pending.add_done_callback(accepted)
                    follower = await self.result(pending, task_id)
                    if not follower.accepted:
                        raise RuntimeError("Controller rejected the planned path")
                    follow_result = follower.get_result_async()
                    follow_results[pending] = follow_result
                    current_points, last_send = points, now
                    sent_window = window
                    revision = (
                        self.tasks.snapshot(task_id, include_paths=False)[
                            "path_revision"
                        ]
                        + 1
                    )
                    self.execution_progress.update(
                        path=points, updated_at=time.monotonic(),
                        update_reason=trigger if revision > 1 else 'initial',
                        update_count=revision-1)
                    self.tasks.update(
                        task_id,
                        state="navigating",
                        path_revision=revision,
                        execution_path=points,
                        reason=None,
                    )
                    event_pose = {k: position.get(k) for k in ("x", "y", "yaw")}
                    if replaced:
                        self.record_event(
                            "replan",
                            trigger=trigger,
                            revision=revision,
                            old_path_m=round(old_path_m, 2),
                            new_path_m=round(length(points), 2),
                            lateral_m=round(lateral_m, 2),
                            pose=event_pose,
                        )
                        if obstruction is not None:
                            self.record_event(
                                "obstacle",
                                **obstruction,
                                path_m=round(old_path_m, 2),
                                pose=event_pose,
                            )
                    else:
                        self.record_event(
                            "plan",
                            trigger=trigger,
                            revision=revision,
                            path_m=round(length(points), 2),
                            pose=event_pose,
                        )
                    recovery_reset = False
                    self.stopping = False
                    if getattr(self, 'handled_route_revision', 0) != recovery_used[-1]:
                        self.stopping = True
                        if not await self.release_controller(follow_requests, follow_results):
                            raise RuntimeError("Cannot release superseded route")
                        continue
                    self.active_controller = controller_id
                    self.path_pub.publish(path)
                await self.pause(0.1)
        except InterruptedError as error:
            outcome, reason = "canceled", str(error)
            if (
                self.tasks.snapshot(task_id, include_paths=False)["reason"]
                == "Simulation clock moved backward"
            ):
                outcome, reason = "failed", "Simulation clock moved backward"
        except Exception as error:
            reason = str(error)
            self.tasks.update(task_id, state="canceling", reason=reason)
            self.get_logger().error(
                f"Task {task_id}: {reason}\n{traceback.format_exc()}"
            )
        finally:
            if self.owner == task_id:
                if self.clock_rewound:
                    outcome, reason = "failed", "Simulation clock moved backward"
                self.stopping = True
                self.align_override = None
                self.route_guidance = None
                released = await self.release_controller(
                    follow_requests, follow_results
                )
                stopped = stop_confirmed or await self.confirm_stop()
                if not released or not stopped:
                    self.stop_failure = (
                        ((reason + "; ") if reason else "")
                        + "Could not confirm controller release and robot stop; waiting for verified stop"
                    )
                    self.stop_recovery = (follow_requests, follow_results)
                    outcome, reason = "failed", self.stop_failure
                self.tasks.update(
                    task_id,
                    state=outcome,
                    reason=reason,
                    completed_sim_s=self.get_clock().now().nanoseconds / 1e9,
                    completion_pose=completion_pose or self.pose(),
                )
                with self.state_lock:
                    self.owner = None
            else:
                self.tasks.update(
                    task_id,
                    state=outcome,
                    reason=reason,
                    completed_sim_s=self.get_clock().now().nanoseconds / 1e9,
                    completion_pose=self.pose(),
                )
            self.handles.pop(task_id, None)
            self.requests.pop(task_id, None)
            self.cancel_sent.discard(task_id)
            self.record_end(outcome, reason)
            if handle.is_cancel_requested:
                handle.canceled()
            elif outcome == "succeeded":
                handle.succeed()
            else:
                handle.abort()
        return NavigateToPose.Result()

    def destroy_node(self):
        if rclpy.ok():
            self.command_pub.publish(Twist())
        if self.http is not None:
            self.http.shutdown()
            self.http.server_close()
        self.server.destroy()
        super().destroy_node()
