"""ROS execution worker. Sensors/localization are external providers."""

import argparse
import base64
import collections
import json
import math
from pathlib import Path
import signal
import threading
import time

import yaml

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from action_msgs.srv import CancelGoal
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .localization_policy import correction_pending
from .configuration import load_runtime
from .recorder import Recorder
from .core.scan_health import acquisition_time, acquisition_monotonic, healthy_scan
from .core.straighten import straighten
from .core.gait import GaitSchedule, FLAT, STAIRS, chassis_prepared
from .core.guidance import projection
from .core.scan_gate import stairs_obstacle_off
from std_srvs.srv import Empty
from .core.tasks import TaskStore, TERMINAL
from .core.speed_limit import SpeedLimit
from .executor import Executor, LATCHED
from .http import serve, ApiError
from .requests import submit
from .heading_calibration import StraightSurvey, forward_obstacle
from .localization_policy import continuation_allowed, arrival_confirmed


class OutdoorExecutor(Executor):
    def __init__(self, runtime_file):
        # Do not start the upstream business API, scene loader or localizer.
        from rclpy.node import Node

        Node.__init__(self, "outdoor_execution")
        self.runtime = load_runtime(runtime_file)
        self.config = self.runtime["policy"]
        self.speed_limit = SpeedLimit(self.config)
        self.speed_lock = threading.Lock()
        params = yaml.safe_load(Path(self.runtime['params_file']).read_text())
        self.planner_allow_unknown = params['planner_server']['ros__parameters']['GridBased'].get('allow_unknown', True)
        self.hardware = True
        self.base_frame = "base_link"
        self.arrival_tolerance = 0.5
        self.diagnostic = False  # Output isolation is an explicit topic remap, not a readiness failure.
        self.group = ReentrantCallbackGroup()
        # Keep the high-rate IMU stream away from the default callback group,
        # where point-cloud preview and other callbacks can delay it.
        self.imu_group = MutuallyExclusiveCallbackGroup()
        self.cloud_group = MutuallyExclusiveCallbackGroup()
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.tf = Buffer()
        # Pose readiness needs current transforms; a long queue can keep this
        # listener seconds behind the broadcaster under concurrent callbacks.
        self.tf_node = Node("outdoor_execution_tf")
        self.tf_listener = TransformListener(
            self.tf, self.tf_node, spin_thread=True, qos=QoSProfile(depth=1))
        self.tasks = TaskStore(journal=Path(self.runtime["run_dir"]) / "tasks.json")
        self.stats, self.lifecycle, self.lifecycle_pending = {}, {}, {}
        self.clock_value, self.clock_changed = None, 0.0
        self.clock_rewound = False
        self.global_map = self.local_map = None
        self.costmap_view_cache = {}
        self.raw_command, self.raw_received = Twist(), 0.0
        self.cloud_preview, self.cloud_preview_at = None, -math.inf
        self.velocity, self.velocity_at = (math.inf, math.inf), 0.0
        self.owner, self.stopping = None, True
        self.heading_survey = StraightSurvey()
        self.heading_save_started = False
        self.align_override = None
        self.route_guidance = None
        self.stop_failure = None
        self.stop_recovery = None
        self.stop_recovering = False
        self.handles, self.requests, self.cancel_sent = {}, {}, set()
        self.state_lock = threading.RLock()
        self.geo, self.geo_at = {}, -math.inf
        self.guard, self.guard_at = {}, -math.inf
        self.chassis, self.chassis_at = {}, -math.inf
        self.service_active = False
        self.startup_stopped, self.stationary_since = False, None
        self.path_client = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose", callback_group=self.group
        )
        self.follow_client = ActionClient(
            self, FollowPath, "follow_path", callback_group=self.group
        )
        self.navigate_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose", callback_group=self.group
        )
        self.cancel_client = self.create_client(
            CancelGoal,
            "navigate_to_pose/_action/cancel_goal",
            callback_group=self.group,
        )
        self.lifecycle_clients = {
            n: self.create_client(
                GetState, f"/{n}/get_state", callback_group=self.group
            )
            for n in ("planner_server", "controller_server", "velocity_smoother")
        }
        self.lifecycle_manager = self.create_client(
            ManageLifecycleNodes, "/outdoor_lifecycle/manage_nodes", callback_group=self.group
        )
        self.startup_request = None
        self.command_pub = self.create_publisher(Twist, "/outdoor/safe_command", 10)
        self.scan, self.scan_at = None, -math.inf
        self.obstacles_off = False
        self.obstacle_scan_pub = self.create_publisher(
            LaserScan, "/outdoor/obstacle_scan", qos_profile_sensor_data
        )
        self.clear_costmaps = [
            self.create_client(Empty, name)
            for name in (
                "/global_costmap/clear_entirely_global_costmap",
                "/local_costmap/clear_entirely_local_costmap",
            )
        ]
        self.gait_schedule = self.gait_task = None
        self.gait_logged = self.gait_requested_at = None
        self.gait_pub = (self.create_publisher(String, self.runtime["gait_output_topic"], 10)
                         if self.runtime.get("gait_switching_enabled", False) else None)
        self.path_pub = self.create_publisher(
            NavPath, "/navigation/execution_path", LATCHED
        )
        self.record = self.runtime.get("record") or {}
        self.recorder = (
            Recorder(self.record, self.runtime.get("run_dir", "rbnx-build/runtime"))
            if self.record.get("enabled", True)
            else None
        )
        # The writer thread owns encoding and disk I/O; callbacks only cache.
        # 50 s of 100 Hz IMU data; the recorder drains this at state_hz.
        self.imu_samples = collections.deque(maxlen=5000)
        self.scan_recorded_at = -math.inf
        self.safe_command, self.safe_received = Twist(), 0.0
        self.odom_twist = (0.0, 0.0)
        # Keep each stream ordered while allowing fresh scans and steering
        # commands to bypass slower costmap callbacks.
        latest = self.config.get("low_latency_inputs", False)
        depth = 1 if latest else 10
        sensor = (QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                  if latest else qos_profile_sensor_data)
        for kind, name, callback, qos in (
            (OccupancyGrid, "/global_costmap/costmap", self.on_global, LATCHED),
            (OccupancyGrid, "/local_costmap/costmap", self.on_local, LATCHED),
            (Odometry, "/outdoor/odom", self.on_odom, depth),
            (Twist, "/navigation/controller_command", self.on_command, depth),
            (Twist, "/outdoor/safe_command", self.on_safe, depth),
            (String, "/outdoor/localization", self.on_geo, depth),
            (String, "/outdoor/command_status", self.on_guard, depth),
            (String, "/outdoor/chassis_status", self.on_chassis, 10),
            (LaserScan, "/outdoor/scan", self.on_scan, sensor),
        ):
            group = MutuallyExclusiveCallbackGroup()
            self.create_subscription(kind, name, callback, qos, callback_group=group)
        # Keep the preview independent of the high-rate IMU recorder.
        self.create_subscription(
            PointCloud2, "/outdoor/cloud_for_scan", self.on_cloud_preview,
            sensor, callback_group=self.cloud_group,
        )
        if self.recorder is not None and self.record.get("imu_enabled", True):
            self.create_subscription(
                Imu, self.record.get("imu_topic", "/wit_10axis/data"),
                self.on_imu,
                QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT),
                callback_group=self.imu_group,
            )
        self.server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            handle_accepted_callback=self.on_accepted,
            callback_group=self.group,
        )
        for interval, callback in (
            (0.05, self.safety_tick),
            (0.1, self.dispatch),
            (1.0, self.poll_lifecycle),
            (1.0, self.recover_stop),
            (0.1, self.check_stationary),
            (1.0 / max(1.0, self.record.get("state_hz", 10.0)), self.record_tick),
        ):
            self.create_timer(
                interval, callback, clock=self.steady, callback_group=self.group
            )
        if not latest:
            self.create_timer(0.1, self.scan_gate_tick, clock=self.steady, callback_group=self.group)
        self.controller_parameters = self.create_client(
            SetParametersAtomically,
            "/controller_server/set_parameters_atomically",
            callback_group=self.group,
        )
        self.http = serve(
            self, port=self.runtime.get("http_port", 19975), host="127.0.0.1"
        )

    def check_stationary(self):
        now = time.monotonic()
        stopped = (
            now - self.velocity_at < self.config.get("localization_timeout_s", 3.0)
            and self.velocity[0] <= self.config["stopped_linear_mps"]
            and self.velocity[1] <= self.config["stopped_angular_rps"]
        )
        self.stationary_since = (
            (now if self.stationary_since is None else self.stationary_since)
            if stopped
            else None
        )
        if (
            self.stationary_since is not None
            and now - self.stationary_since >= self.config["stop_hold_s"]
        ):
            self.startup_stopped = True

    async def recover_stop(self):
        # Recover readiness only; the failed task remains failed.
        if (not self.stop_failure or self.stop_recovery is None or self.owner is not None
                or self.stop_recovering or self.clock_rewound):
            return
        self.stop_recovering = True
        try:
            requests, results = self.stop_recovery
            if await self.release_controller(requests, results) and await self.confirm_stop():
                self.stop_failure = None
                self.stop_recovery = None
                self.startup_stopped = True
        finally:
            self.stop_recovering = False

    def on_cloud_preview(self, msg):
        """Cache a downsampled lidar cloud for the read-only 3D page view."""
        if self.config.get("low_latency_inputs") and time.monotonic() - self.cloud_preview_at < .25:
            return
        from .core.cloud_view import parse_xyz, voxel_downsample

        try:
            xyz = parse_xyz(msg)
        except ValueError:
            return
        points = voxel_downsample(xyz, 0.06, 6000)
        stamp = msg.header.stamp
        payload = {
            "ok": True,
            "frame_id": msg.header.frame_id or "base_link",
            "count": int(len(points)),
            "stamp_s": float(stamp.sec) + float(stamp.nanosec) * 1e-9,
            "points_b64": base64.b64encode(
                points.astype("<f4").tobytes()).decode(),
        }
        with self.state_lock:
            self.cloud_preview, self.cloud_preview_at = payload, time.monotonic()

    def cloud_snapshot(self):
        from .http import ApiError

        with self.state_lock:
            payload, age = self.cloud_preview, time.monotonic() - self.cloud_preview_at
        if payload is None:
            raise ApiError(503, "Waiting for the lidar cloud")
        if age > 3.0:
            raise ApiError(503, "Lidar cloud is stale")
        return payload

    def gait_tick(self):
        with self.state_lock:
            task = self.tasks.snapshot(self.owner) if self.owner else None
            if (self.gait_pub is None or not task or task["cancel_requested"]
                    or task["state"] not in ("planning", "navigating", "replanning")
                    or not task.get("intervals")):
                self.gait_schedule = self.gait_task = None
                self.gait_logged = self.gait_requested_at = None
                return
            if self.gait_task != task["task_id"]:
                self.gait_schedule = GaitSchedule(task["reference_path"], task["intervals"],
                    max_speed=self.config.get("max_speed_mps", .4),
                    position_slack=self.config.get("fixed_arrival_m", 1.),
                    confirm_s=self.config.get("stop_hold_s", 1.))
                self.gait_task = task["task_id"]
            position = self.pose()
            if position is None or not 0 <= position["age_s"] < self.config.get("pose_timeout_s", 3.0):
                return
            now, body = time.monotonic(), self.chassis
            motion_age = body.get("motion_feedback_age_s")
            motion_age = motion_age if type(motion_age) in (float, int) else math.inf
            received_age = now - self.chassis_at
            health = self.status(False)["health"]
            if not health.get('localization') or not health.get('tf', True):
                return
            eligible = (all(v for k, v in health.items() if k != "chassis")
                        and chassis_prepared(body, received_age))
            guidance = getattr(self, 'route_guidance', None)
            if guidance is None:
                self.command_pub.publish(Twist())
                return
            command, status = self.gait_schedule.tick(
                position, now, body.get("gait"), motion_age + received_age, eligible,
                motion_ready=body.get("ready") is True and eligible,
                stopped=(self.stationary_since is not None
                         and now-self.stationary_since >= self.config["stop_hold_s"]
                         and now-self.velocity_at < self.config.get("localization_timeout_s", 3.0)),
                timeout_s=self.config["gait_switch_timeout_s"],
                prepare_timeout_s=self.config.get("gait_prepare_timeout_s", 15.),
                guidance=guidance)
            supported = body.get('supported_gaits')
            if status['target_gait'] and (not isinstance(supported, list) or status['target_gait'] not in supported):
                command = None
                status.update(failed=True, confirmed=False, motion_allowed=False, reason='unsupported_gait')
            if command is not None:
                self.gait_pub.publish(String(data=command))
            self.tasks.update(task["task_id"], gait_status=status)
            self.log_gait(status, now, position)
            if not status["motion_allowed"]:
                self.command_pub.publish(Twist())

    def log_gait(self, status, now, position):
        """Timeline of gait requests, waits and timeouts; silent without a record."""
        recorder = getattr(self, "recorder", None)
        if recorder is None or not recorder.active:
            return
        target, reason = status.get("target_gait"), status.get("reason")
        confirmed, failed = bool(status.get("confirmed")), bool(status.get("failed"))
        previous = getattr(self, "gait_logged", None)
        previous_target, previous_reason, previous_failed = previous or (None, None, False)
        since = getattr(self, "gait_requested_at", None)
        waited = round(now - since, 2) if since is not None else None
        fields = {
            "target": target,
            "actual": status.get("actual_gait"),
            "station_m": status.get("route_progress_m"),
            "attempts": status.get("attempts"),
            "pose": {k: position.get(k) for k in ("x", "y", "yaw")},
        }
        if target != previous_target:
            self.gait_requested_at = now
            recorder.event("gait_request", **fields)
        elif failed and not previous_failed:
            recorder.event("gait_timeout", reason=reason, waited_s=waited, **fields)
        elif confirmed and previous_reason is not None:
            recorder.event("gait_ready", waited_s=waited, **fields)
        elif reason is not None and reason != previous_reason:
            recorder.event("gait_wait", reason=reason, waited_s=waited, **fields)
        self.gait_logged = (target, reason, failed)
        if confirmed or target is None:
            self.gait_requested_at = None

    def safety_tick(self):
        with self.state_lock:
            if self.heading_survey.active:
                self.calibration_tick()
                return
        if correction_pending(self.geo, getattr(self, "handled_recovery", 0),
                              getattr(self, "handled_epoch", None)):
            self.command_pub.publish(Twist())
            return
        with self.state_lock:
            self.gait_tick()
            return super().safety_tick()

    def calibration_request(self, payload):
        with self.state_lock:
            survey = self.heading_survey
            action = payload.get('action')
            if action == 'cancel':
                if survey.phase == 'saving':
                    return dict(ok=True, detail='Robot stopped; saving calibration result')
                survey.token = None
                if survey.active:
                    survey.fail('User stopped calibration; previous configuration kept', canceled=True)
                    self.command_pub.publish(Twist())
                return dict(ok=True, calibration=survey.snapshot())
            if action not in ('prepare', 'start'):
                raise ValueError('Unknown calibration action')
            if survey.active or self.owner is not None or any(
                    t.state not in TERMINAL for t in self.tasks.tasks.values()):
                raise ValueError('Finish navigation or an active calibration first')
            self.calibration_health()
            if (not self.stationary_since or time.monotonic()-self.stationary_since < self.config['stop_hold_s']):
                raise ValueError('Stop the robot and hold it still first')
            if forward_obstacle(self.scan, self.config['footprint_radius_m']):
                raise ValueError('Obstacle within 2 m ahead; choose open flat ground')
            if action == 'prepare':
                return survey.prepare(time.monotonic(), payload.get('distance_m', 10.))
            survey.start(payload.get('token'), self.geo, time.monotonic())
            survey.phase = 'preparing'
            self.heading_gait_requested = -math.inf
            self.heading_save_started = False
            self.heading_progress = (survey.distance, time.monotonic())
            self.stopping = True
            return dict(ok=True, calibration=survey.snapshot())

    def calibration_health(self):
        status = self.status(False)
        if not status['ready']:
            raise ValueError('Calibration not ready: '+', '.join(status['not_ready_reasons']))
        if self.geo.get('estimator_mode') != 'rtk':
            raise ValueError('Heading calibration requires direct RTK position mode')
        if not self.geo.get('heading_calibration', {}).get('enabled'):
            raise ValueError('Localization service has not enabled heading calibration saving')
        if self.geo.get('grade') != 'fixed':
            raise ValueError('Heading calibration requires an RTK fixed solution')
        hacc = (self.geo.get('rtk') or {}).get('horizontal_accuracy_m')
        if type(hacc) not in (int,float) or not math.isfinite(hacc) or hacc <= 0:
            raise ValueError('RTK position accuracy data unavailable')
        if self.chassis.get('gait') != 'flat':
            raise ValueError('Select flat gait first')
        if not chassis_prepared(self.chassis, time.monotonic()-self.chassis_at):
            raise ValueError('Chassis not ready: check navigation mode, standing state and feedback connection')
        if self.chassis.get('ready') is not True:
            if self.heading_survey.phase in ('running', 'stopping'):
                raise ValueError('Navigation flat gait exited; calibration stopped')
            if self.gait_pub is None:
                raise ValueError('Automatic gait switching is not enabled in this deployment')
        if self.geo.get('imu_stream', {}).get('state') != 'normal':
            raise ValueError('IMU data incomplete; restore the connection first')

    def calibration_tick(self):
        survey, output = self.heading_survey, Twist()
        try:
            if survey.phase != 'saving':
                self.calibration_health()
                if survey.phase == 'preparing':
                    now = time.monotonic()
                    if self.chassis.get('gait') == 'flat' and self.chassis.get('ready') is True:
                        survey.points, survey.last_fix = [], None
                        survey.observe(self.geo)
                        survey.phase = 'running'
                        self.heading_progress = (0., now)
                    elif now-survey.started >= self.config['gait_switch_timeout_s']:
                        raise ValueError('Gait switch to navigation flat mode timed out; walking has not started. Check chassis status')
                    else:
                        if (self.velocity[0] > self.config['stopped_linear_mps']
                                or self.velocity[1] > self.config['stopped_angular_rps']):
                            raise ValueError('Robot did not stay still during the gait switch; calibration stopped')
                        if forward_obstacle(self.scan, self.config['footprint_radius_m']):
                            raise ValueError('Obstacle within 2 m ahead; calibration did not start')
                        if now-self.heading_gait_requested >= 1.:
                            self.gait_pub.publish(String(data='flat'))
                            self.heading_gait_requested = now
                        self.command_pub.publish(output)
                        return
                stamp = (self.scan.header.stamp.sec, self.scan.header.stamp.nanosec)
                stopped = (self.velocity[0] <= self.config['stopped_linear_mps']
                           and self.velocity[1] <= self.config['stopped_angular_rps'])
                output.linear.x = min(self.config['max_speed_mps'], survey.tick(
                    self.geo, time.monotonic(), stopped, self.config['stop_hold_s'],
                    forward_obstacle(self.scan, self.config['footprint_radius_m']), stamp))
                distance, at = self.heading_progress
                if survey.distance-distance >= .5:
                    self.heading_progress = (survey.distance, time.monotonic())
                elif time.monotonic()-at > self.config['controller_patience_s']:
                    survey.fail('Calibration walk made no progress; previous configuration kept')
                    output = Twist()
        except (ValueError, KeyError, TypeError) as error:
            survey.fail(str(error))
            output = Twist()
        # Keep the existing independent command watchdog in the output chain.
        self.command_pub.publish(output)
        if survey.phase == 'saving' and not self.heading_save_started:
            self.heading_save_started = True
            threading.Thread(target=self.save_heading_survey, daemon=True).start()

    def save_heading_survey(self):
        from urllib.request import Request, urlopen
        survey = self.heading_survey
        try:
            request = Request('http://127.0.0.1:19980/heading-calibration',
                              data=json.dumps(survey.result).encode(),
                              headers={'Content-Type':'application/json'}, method='POST')
            with urlopen(request, timeout=5) as response:
                saved = json.load(response)
            if not saved.get('ok'):
                raise ValueError(saved.get('error', 'Heading save failed'))
            with self.state_lock:
                survey.result.update(saved=True, config_path=saved['path'])
                survey.phase = 'succeeded'
        except Exception as error:
            with self.state_lock:
                survey.fail('Robot stopped; calibration save failed: '+str(error))

    def controller_id(self):
        return "StairsFollowPath" if self.gait_schedule and self.gait_schedule.target == STAIRS else "FollowPath"

    def motion_allowed(self, task):
        if not task or not task.get("intervals"):
            return True
        state = task.get("gait_status") or {}
        now = time.monotonic()
        return (state.get("motion_allowed") is True
                and (getattr(self, "align_override", None) is None or state.get("target_gait") == FLAT)
                and self.chassis.get('ready') is True
                and chassis_prepared(self.chassis, now-self.chassis_at)
                and self.chassis.get("gait") == state.get("target_gait")
                and getattr(self, "active_controller", None) == self.controller_id()
                and (self.gait_schedule is None or
                     self.gait_schedule.route.revision == getattr(self, "handled_route_revision", 0)))

    async def synchronize_localization(self, task_id):
        recovery = (self.geo.get("fusion") or {}).get("recovery_id", 0)
        epoch = (self.geo.get("navigation_sample") or {}).get("epoch")
        changed = correction_pending(self.geo, getattr(self, "handled_recovery", 0),
                                     getattr(self, "handled_epoch", None))
        if changed:
            self.stopping = True
            self.command_pub.publish(Twist())
            requests = getattr(self, "active_follow_requests", [])
            results = getattr(self, "active_follow_results", {})
            if not await self.release_controller(requests, results) or not await self.confirm_stop():
                raise RuntimeError("Cannot release controller after localization correction")
            self.handled_recovery = recovery
            self.tasks.update(task_id, state="replanning", reason="Localization corrected/reset; replanning")
        if epoch is not None:
            self.handled_epoch = epoch
        return changed

    async def wait_for_ready_pose(self, task_id):
        await self.synchronize_localization(task_id)
        was_stopping = self.stopping
        while True:
            position = await super().wait_for_ready_pose(task_id)
            if await self.synchronize_localization(task_id):
                was_stopping = True
                continue
            self.gait_tick()
            route = self.gait_schedule.route if self.gait_schedule else None
            revision = route.revision if route else 0
            if revision != getattr(self, 'handled_route_revision', 0):
                self.stopping = True
                self.command_pub.publish(Twist())
                if not await self.release_controller(self.active_follow_requests, self.active_follow_results):
                    raise RuntimeError("Cannot release controller after route relocation")
                if not await self.confirm_stop():
                    raise RuntimeError("Cannot confirm stop after route relocation")
                self.active_controller = None
                self.handled_route_revision = revision
            task = self.tasks.snapshot(task_id, include_paths=False)
            gait = task.get("gait_status") or {}
            if gait.get("failed"):
                raise RuntimeError("Gait switch failed; robot stopped: "+str(gait.get("reason")))
            if not task.get("intervals") or gait.get("motion_allowed"):
                self.stopping = was_stopping
                return position
            self.stopping = True
            self.command_pub.publish(Twist())
            await self.pause(.05)

    def path_obstruction(self, points, position):
        if self.controller_id() == "StairsFollowPath":
            return None
        return super().path_obstruction(points, position)

    def path_obstructed(self, points, position):
        return self.path_obstruction(points, position) is not None

    def on_geo(self, msg):
        self._state(msg, "geo")
        if self.owner and correction_pending(self.geo, getattr(self, "handled_recovery", 0),
                                             getattr(self, "handled_epoch", None)):
            self.stopping = True
            self.command_pub.publish(Twist())

    def on_guard(self, msg):
        before = tuple((self.guard or {}).get("blocked_reasons") or ())
        self._state(msg, "guard")
        after = tuple((self.guard or {}).get("blocked_reasons") or ())
        if after != before and self.recorder is not None:
            self.recorder.event("blockers", reasons=list(after))

    def on_chassis(self, msg):
        before = (self.chassis or {}).get("gait")
        with self.state_lock:
            self._state(msg, "chassis")
        after = (self.chassis or {}).get("gait")
        if after != before and self.recorder is not None:
            self.recorder.event("gait", gait=after)

    def on_safe(self, msg):
        self.safe_command, self.safe_received = msg, time.monotonic()

    def on_imu(self, msg):
        """Cache one sample; the writer thread formats and encodes it."""
        if self.recorder is None or not self.recorder.active:
            return
        q = msg.orientation
        roll = math.atan2(
            2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)
        )
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
        )
        a, g = msg.linear_acceleration, msg.angular_velocity
        stamp = msg.header.stamp
        stamp_s = stamp.sec + stamp.nanosec * 1e-9
        self.imu_samples.append(
            (
                time.time(),
                time.monotonic(),
                stamp_s,
                a.x, a.y, a.z,
                g.x, g.y, g.z,
                roll, pitch, yaw,
            )
        )

    def input_ages(self, now):
        stamps = {
            "scan": self.scan_at, "localization": self.geo_at,
            "command_guard": self.guard_at, "controller": self.raw_received,
            "safe": self.safe_received, "velocity": self.velocity_at,
            "local_map": self.stats.get("local_map"), "global_map": self.stats.get("global_map"),
        }
        return {key: round(max(0., now - stamp), 4)
                if stamp and math.isfinite(stamp) else None for key, stamp in stamps.items()}

    def record_tick(self):
        recorder = self.recorder
        if recorder is None or not recorder.active:
            return
        now = time.monotonic()
        samples = []
        while self.imu_samples:
            t, mono, stamp_s, ax, ay, az, gx, gy, gz, roll, pitch, yaw = (
                self.imu_samples.popleft()
            )
            samples.append(
                {
                    "t": t, "mono": mono, "stamp_s": stamp_s,
                    "a": [ax, ay, az], "g": [gx, gy, gz],
                    "rpy": [roll, pitch, yaw],
                }
            )
        if samples:
            recorder.imu(samples)
        if now - self.scan_recorded_at >= 1.0 / self.record.get("scan_hz", 2.0):
            if self.scan is not None and now - self.scan_at < self.config[
                "sensor_timeout_s"
            ]:
                self.scan_recorded_at = now
                recorder.scan(
                    [
                        round(value, 2) if math.isfinite(value) else None
                        for value in self.scan.ranges
                    ]
                )
        geo = self.geo or {}
        sample = geo.get("navigation_sample") or {}
        pose, odom = geo.get("pose") or {}, sample.get("odom_pose") or {}
        chassis, guard = self.chassis or {}, self.guard or {}
        task_state = None
        if self.owner:
            try:
                task_state = self.tasks.snapshot(
                    self.owner, include_paths=False
                )["state"]
            except (KeyError, TypeError):
                task_state = None
        command, safe = self.raw_command, self.safe_command
        status = self.status(False)
        navigation = status['navigation_progress']
        event_key = (navigation['action'], navigation['obstacle_state'], navigation['update_count'])
        if event_key != getattr(self, 'navigation_logged', None):
            recorder.event('navigation', **navigation)
            self.navigation_logged = event_key
        recorder.state(
            task=task_state,
            navigation=navigation,
            pose={"x": pose.get("x"), "y": pose.get("y"), "yaw": pose.get("yaw")}
            if pose
            else None,
            odom={"x": odom.get("x"), "y": odom.get("y"), "yaw": odom.get("yaw")}
            if odom
            else None,
            grade=geo.get("grade"),
            pose_age=geo.get("pose_age_s"),
            **({"input_age_s": status["input_age_s"]} if "input_age_s" in status else {}),
            heading=(geo.get("heading") or {}).get("body_yaw_enu_rad"),
            raw_imu_yaw_deg=(geo.get('imu_stream') or {}).get('yaw_deg'),
            cmd={"v": command.linear.x, "w": command.angular.z}
            if self.raw_received
            else None,
            safe={"v": safe.linear.x, "w": safe.angular.z}
            if self.safe_received
            else None,
            out=guard.get("output"),
            actual={"v": self.odom_twist[0], "w": self.odom_twist[1]}
            if self.odom_twist
            else None,
            chassis={
                "gait": chassis.get("gait"),
                "posture": chassis.get("posture"),
                "ready": chassis.get("ready"),
            },
            blockers=guard.get("blocked_reasons") or [],
        )

    def _state(self, msg, name):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict):
                raise ValueError("Expected object")
            setattr(self, name, value)
            setattr(self, name + "_at", time.monotonic())
        except (ValueError, TypeError):
            setattr(self, name, {})

    def on_scan(self, msg):
        now_s = self.get_clock().now().nanoseconds / 1e9
        if not healthy_scan(msg, now_s, self.config["sensor_timeout_s"]):
            return
        if self.scan is not None and acquisition_time(msg) <= acquisition_time(self.scan):
            return
        self.scan = msg
        self.scan_at = acquisition_monotonic(msg, now_s, time.monotonic())
        self.stats["lidar"] = self.scan_at
        if self.config.get("low_latency_inputs"):
            self.scan_gate_tick()

    def stairs_active(self):
        task = self.tasks.snapshot(self.owner, include_paths=False) if self.owner else None
        return stairs_obstacle_off(
            (task or {}).get("gait_status"),
            self.config["stairs_disable_obstacle_layer"],
        )

    def scan_gate_tick(self):
        """Stop marking lidar returns as obstacles while the stair gait runs.

        The sensor topic stays the real scan for the guard and any observer;
        only the obstacle layer's copy is withheld. Existing marks are cleared
        through Nav2's own service instead of publishing a fabricated scan.
        """
        scan = self.scan
        if scan is None:
            return
        stairs = self.stairs_active()
        if stairs != self.obstacles_off:
            self.obstacles_off = stairs
            if stairs:
                for client in self.clear_costmaps:
                    if client.service_is_ready():
                        client.call_async(Empty.Request())
        if stairs:
            return
        if time.monotonic() - self.scan_at >= self.config["sensor_timeout_s"]:
            return
        self.obstacle_scan_pub.publish(scan)

    def navigation_progress(self, now, task, pose, health):
        progress = dict(getattr(self, 'execution_progress', {}))
        active = bool(task and task['state'] not in TERMINAL)
        guidance = getattr(self, 'route_guidance', None)
        valid_pose = active and guidance is not None and health.get('tf') and health.get('localization') and health.get('heading')
        waypoint = guidance.next_waypoint(pose) if valid_pose else None
        waiting = progress.get('waiting_since')
        action = 'idle'
        if active:
            if task.get('cancel_requested') or task['state'] == 'canceling':
                action = 'stopping'
            elif not all(health.get(k) for k in ('localization', 'heading', 'tf')):
                action = 'waiting_localization'
            elif not all(health.values()):
                action = 'waiting_health'
            elif task.get('intervals') and not (task.get('gait_status') or {}).get('motion_allowed'):
                action = 'waiting_gait'
            elif waiting is not None:
                action = 'waiting_path'
            elif progress.get('phase') == 'aligning':
                action = 'aligning'
            else:
                action = {'navigating': 'following', 'replanning': 'replanning'}.get(task['state'], 'planning')
        obstacle, hit = 'idle', None
        if active:
            if self.stairs_active():
                obstacle = 'disabled'
            elif not all(health.get(k) for k in ('lidar', 'global_map', 'localization', 'tf')):
                obstacle = 'stale'
            elif not progress.get('path'):
                obstacle = 'unknown'
            else:
                hit = self.path_obstruction(progress['path'], pose)
                obstacle = 'blocked' if hit else 'clear'
        bearing = waypoint.get('yaw_rad') if waypoint else None
        error = (math.atan2(math.sin(bearing-pose['yaw']), math.cos(bearing-pose['yaw']))
                 if bearing is not None else None)
        return dict(active=active, action=action, obstacle_state=obstacle, obstruction=hit,
                    next_waypoint=waypoint, heading_error_rad=error,
                    waypoint_distance_m=math.hypot(waypoint['x']-pose['x'], waypoint['y']-pose['y']) if waypoint else None,
                    reference_deviation_m=guidance.reference_deviation(pose) if valid_pose else None,
                    waiting_s=max(0., now-waiting) if active and waiting is not None else 0.,
                    update_count=progress.get('update_count', 0), update_reason=progress.get('update_reason'),
                    update_age_s=max(0., now-progress['updated_at']) if progress.get('updated_at') is not None else None)

    def speed_limit_status(self):
        return self.speed_limit.snapshot()

    def _set_stairs_speed(self, speed):
        if not self.runtime.get("gait_switching_enabled"):
            raise ValueError("Stairs are unavailable on this deployment")
        if not self.controller_parameters.service_is_ready():
            raise ValueError("Controller parameter service is unavailable")
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter("StairsFollowPath.desired_linear_vel", value=speed).to_parameter_msg()]
        # Called from the HTTP thread, never hold the ROS command lock while waiting.
        future = self.controller_parameters.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(2.):
            raise ValueError("Controller speed update unconfirmed; retry the explicit setting")
        result = future.result().result
        if not result.successful:
            raise ValueError(result.reason or "Stair controller rejected speed")

    def set_speed_limit(self, payload, adjust=False):
        with self.speed_lock:
            return self.speed_limit.update(payload, adjust, self._set_stairs_speed)

    def status(self, include_task=True):
        # Snapshot the feedback and its receive time together, before taking now.
        with self.state_lock:
            body, received = self.chassis, self.chassis_at
        now = time.monotonic()
        c = self.config
        g = self.geo
        t = c["sensor_timeout_s"]
        chassis_fresh = 0 <= now-received < t
        owned = (
            self.tasks.snapshot(self.owner, include_paths=False) if self.owner else None
        )
        health = {
            k: now - self.stats.get(k, -math.inf) < limit
            for k, limit in (("lidar", t), ("global_map", 3), ("local_map", t))
        }
        health.update(
            localization=continuation_allowed(g, owned, c["allow_float_during_fixed_task"])
            and now-self.geo_at < c.get('localization_timeout_s', 3.0),
            heading=bool(g.get("heading", {}).get("ready"))
            if c["heading_source"] == "wit_imu"
            else True,
            calibration=all(
                c[k]
                for k in (
                    "calibrated",
                    "antenna_offset_confirmed",
                    "footprint_confirmed",
                    "cloud_frame_confirmed",
                )
            ),
            motion_enabled=c["motion_enabled"],
            chassis=not c["require_chassis_ready"]
            or (chassis_prepared(body, now-received)
                if self.runtime.get("gait_switching_enabled", False)
                else body.get("ready") is True and chassis_fresh),
            production_mode=True,
            sensor_extrinsics=bool(g.get("extrinsics", {}).get("ready")),
            service_active=self.service_active,
            controller_stopped=self.startup_stopped and self.stop_failure is None,
            odometry=(
                c["feedback_confirmed"]
                if c["localization_mode"] == "rtk_imu"
                else c["odometry_confirmed"]
            )
            and now - self.velocity_at < c.get("localization_timeout_s", 3.0),
            actions=self.path_client.server_is_ready()
            and self.follow_client.server_is_ready(),
            exclusive_owners=not g.get("ownership_conflict", False)
            and not self.guard.get("conflict", False),
            command_guard=now - self.guard_at < t
            and self.guard.get("output_topic") == self.runtime["velocity_output_topic"],
        )
        for name in self.lifecycle_clients:
            value, stamp = self.lifecycle.get(name, (False, 0.0))
            health[name] = value and now - stamp < 5
        pose = self.pose()
        health["tf"] = pose is not None and pose["age_s"] < c.get("pose_timeout_s", 3.0)
        guidance = getattr(self, "route_guidance", None)
        next_waypoint = (guidance.next_waypoint(pose)
                         if guidance is not None and health["tf"] and owned
                         and owned["state"] in ("planning", "navigating", "replanning")
                         and not owned.get("cancel_requested") else None)
        return {
            "schema_version": 1,
            "ready": all(health.values()),
            "health": health,
            **({"input_age_s": self.input_ages(now)} if c.get("low_latency_inputs") else {}),
            "localization_grade": g.get("grade"),
            "localization_data_fresh": now-self.geo_at < c.get('localization_timeout_s', 3.0),
            "fusion": g.get("fusion"),
            "imu_stream": g.get("imu_stream") if now-self.geo_at < c.get('localization_timeout_s', 3.0) else None,
            "new_task_ready": g.get("grade") in ("fixed", "float") and all(health.values()),
            "coordinate_reference": g.get("coordinate_reference"),
            "gait_status": owned.get("gait_status") if owned else None,
            "obstacles_from_lidar": not self.stairs_active(),
            "gait_switching_enabled": self.runtime.get("gait_switching_enabled", False),
            "local_avoidance_enabled": not self.owner or self.controller_id() == "FollowPath",
            "heading": g.get("heading"),
            "heading_calibration": self.heading_survey.snapshot(),
            "saved_heading_calibration": g.get('heading_calibration'),
            "rtk": g.get("rtk") if now-self.geo_at < c.get("localization_timeout_s", 3.0) else None,
            "chassis": {**body, "fresh": chassis_fresh},
            "feedback": g.get("feedback"),
            "pose": pose,
            "next_waypoint": next_waypoint,
            "navigation_progress": self.navigation_progress(now, owned, pose, health),
            "command_topic": self.runtime["velocity_output_topic"],
            "not_ready_reasons": [k for k, v in health.items() if not v],
            "speed_limits": self.speed_limit_status(),
            "max_speed_mps": self.speed_limit.values["stairs" if self.controller_id() == "StairsFollowPath" else "flat"],
            "measured_velocity": list(self.velocity)
            if all(math.isfinite(v) for v in self.velocity)
            else None,
            # Signed body twist for displays; the magnitudes above drive the stop checks.
            "measured_twist": list(self.odom_twist)
            if all(math.isfinite(v) for v in self.odom_twist)
            else None,
            "velocity_fresh": now - self.velocity_at < c.get("localization_timeout_s", 3.0),
            "task": self.tasks.snapshot() if include_task else None,
        }

    def submit(self, payload):
        with self.state_lock:
            if self.heading_survey.active:
                raise ApiError(409, 'Finish heading calibration first')
            return submit(self, payload)

    def set_active(self, active):
        with self.state_lock:
            self.service_active = active
            if not active:
                self.stopping = True
                for task in list(self.tasks.tasks.values()):
                    if task.state not in TERMINAL:
                        self.tasks.cancel(task.task_id)
                self.command_pub.publish(Twist())

    def on_goal(self, request):
        p = request.pose.pose.position
        s = self.tasks.snapshot()
        return (
            GoalResponse.ACCEPT
            if s
            and s["state"] == "accepted"
            and s["goal"]["x"] == p.x
            and s["goal"]["y"] == p.y
            and self.status(False)["ready"]
            and not self.heading_survey.active
            and self.geo.get("grade") in ("fixed", "float")
            else GoalResponse.REJECT
        )

    def on_accepted(self, handle):
        if bytes(handle.goal_id.uuid).hex() not in self.tasks.tasks:
            handle.execute()
            return
        return super().on_accepted(handle)

    async def execute(self, handle):
        if bytes(handle.goal_id.uuid).hex() not in self.tasks.tasks:
            handle.abort()
            return NavigateToPose.Result()
        return await super().execute(handle)

    async def wait_for_arrival_confirmation(self, task_id):
        deadline = time.monotonic()+self.config["navigation_recovery_timeout_s"]
        while not arrival_confirmed(self.geo):
            if self.interrupted(task_id):
                raise InterruptedError("Canceled while waiting for RTK at destination")
            self.stopping = True
            self.command_pub.publish(Twist())
            self.tasks.update(task_id, state="planning", reason="Waiting for RTK to confirm arrival")
            if time.monotonic() >= deadline:
                raise RuntimeError("RTK did not recover to confirm arrival; stopped")
            await self.pause(.1)

    def arrival_heading_ok(self, position, goal):
        return (
            "yaw" not in goal
            or abs(
                math.atan2(
                    math.sin(position["yaw"] - goal["yaw"]),
                    math.cos(position["yaw"] - goal["yaw"]),
                )
            )
            <= 0.20
        )

    async def prepare_route(self, route, task_id):
        if not await self.confirm_stop():
            raise RuntimeError("Cannot confirm stationary robot before route execution")
        tolerance = self.tasks.snapshot(task_id)["arrival_tolerance_m"]
        if tolerance is None:
            raise RuntimeError("Task has no GNSS acceptance policy")
        configured = self.config["controller_goal_tolerance_m"]
        effective = min(tolerance, configured)
        self.effective_goal_tolerance = effective
        self.leg_goal_tolerance_used = None
        if effective < configured or getattr(self, "controller_tolerance_overridden", False):
            if not self.controller_parameters.service_is_ready():
                raise RuntimeError("Controller parameter service is unavailable")
            req = SetParametersAtomically.Request()
            req.parameters = [
                Parameter("goal_checker.xy_goal_tolerance", value=float(effective)).to_parameter_msg()
            ]
            # Keep restoration pending even when the request succeeds after our deadline.
            self.controller_tolerance_overridden = True
            result = await self.result(self.controller_parameters.call_async(req), task_id)
            if not result.result.successful:
                raise RuntimeError("Controller rejected the task arrival tolerance")
            self.controller_tolerance_overridden = effective < configured

    async def guided_path(self, guidance, window, position, task_id):
        if self.controller_id() != "StairsFollowPath":
            path = await super().guided_path(guidance, window, position, task_id)
            if not guidance.segmented and path is not None and path.header.frame_id == 'map':
                straighten(path.poses, self.global_map, self.config['footprint_radius_m'],
                           self.get_clock().now().nanoseconds / 1e9, self.config['sensor_timeout_s'])
        else:
            path = self.stairs_path(guidance, window, position)
        goal = self.tasks.snapshot(task_id)["goal"]
        endpoint = path.poses[-1].pose.position if path and path.poses else None
        reaches_final = (endpoint is not None and math.hypot(
            endpoint.x-guidance.points[-1]['x'], endpoint.y-guidance.points[-1]['y'])
            <= self.config.get('planner_tolerance_m', .2)+.01)
        if reaches_final and "yaw" in goal:
            q = path.poses[-1].pose.orientation
            q.z, q.w = math.sin(goal["yaw"]/2), math.cos(goal["yaw"]/2)
        return path

    def stairs_path(self, guidance, window, position):
        # Stairs follow the measured reference; NavFn must not detour around steps.
        path = NavPath()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        vertices = [position, *(guidance.points[i] for i in window)]
        points = [position]
        for a, b in zip(vertices, vertices[1:]):
            steps = max(1, math.ceil(math.hypot(b['x']-a['x'], b['y']-a['y'])/.1))
            points.extend({'x':a['x']+(b['x']-a['x'])*i/steps,
                           'y':a['y']+(b['y']-a['y'])*i/steps} for i in range(1, steps+1))
        for i, point in enumerate(points):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(point["x"]), float(point["y"])
            a, b = (point, points[i+1]) if i+1 < len(points) else (points[i-1], point)
            yaw = math.atan2(b["y"]-a["y"], b["x"]-a["x"])
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            path.poses.append(pose)
        return path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runtime", required=True)
    args, ros = parser.parse_known_args()
    rclpy.init(args=ros, signal_handler_options=SignalHandlerOptions.NO)
    node = OutdoorExecutor(args.runtime)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    stopping = threading.Event()

    def stop(*_):
        node.set_active(False)
        stopping.set()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while not stopping.is_set():
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.shutdown(timeout_sec=20)
        node.tf_listener.executor.shutdown()
        node.tf_listener.dedicated_listener_thread.join()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
