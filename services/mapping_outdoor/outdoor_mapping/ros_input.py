# SPDX-License-Identifier: MulanPSL-2.0
"""Subscribe to discovered inputs and publish only map identity."""
import json
import logging
import math
import threading

from .locomotion import CHASSIS_STATUS, chassis_feedback, feedback_value

log = logging.getLogger(__name__)


class Inputs:
    def __init__(self, provider, mapping, config):
        self.provider, self.mapping, self.config = provider, mapping, config
        self.channels = []
        self.node = self.context = self.executor = self.thread = None
        self.stopping = threading.Event()

    def endpoint(self, contract, provider_id):
        from robonix_api import ATLAS
        matches = ATLAS.find_capability(contract_id=contract, provider_id=provider_id, transport="ros2")
        if len(matches) != 1:
            raise ValueError(f"Expected one provider for {contract}; configure its provider_id")
        channel = self.provider.connect_capability(matches[0], contract, "ros2")
        self.channels.append(channel)
        return channel.endpoint

    def gait_binding(self):
        # Do not inspect, resolve or import any gait configuration for wheels.
        if self.config.get("locomotion_mode", "legged") == "wheeled":
            return {}, None
        gait = self.config.get("gait", {})
        if gait.get('contract') == CHASSIS_STATUS:
            if any(key in gait for key in ('topic', 'msg_type', 'field', 'code_map')):
                raise ValueError('Standard chassis status does not take raw gait settings')
            gait = {**gait, 'msg_type': 'std_msgs/msg/String'}
        elif not (gait.get('msg_type') and gait.get('field')):
            raise ValueError('Legacy raw feedback needs explicit msg_type and field')
        topic = (self.endpoint(gait["contract"], gait.get("provider_id", ""))
                 if gait.get("contract") else gait.get("topic"))
        if not topic:
            raise ValueError("Configure an actual gait capability or explicit external gait topic")
        return gait, topic

    def start(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from rosidl_runtime_py.utilities import get_message
        from rosidl_runtime_py.convert import message_to_ordereddict
        from map.msg import MapLifecycle
        try:
            fix = self.endpoint("robonix/primitive/gnss/fix", self.config.get("gnss_provider_id", ""))
            status = self.endpoint("robonix/primitive/gnss/rtk_status", self.config.get("gnss_provider_id", ""))
            localization = (self.endpoint('robonix/service/localization/status', self.config.get('localization_provider_id', ''))
                            if self.config.get('reference_point') == 'base_link' else None)
            gait, gait_topic = self.gait_binding()
            self.context = rclpy.Context()
            rclpy.init(context=self.context)
            self.node = rclpy.create_node("outdoor_map_inputs", context=self.context)
            log.info("GNSS input domain=%s fix=%s status=%s gait=%s", self.context.get_domain_id(), fix, status, gait_topic)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

            wheeled = self.config.get("locomotion_mode", "legged") == "wheeled"
            def callback(kind, topic):
                seen = False
                def receive(msg):
                    nonlocal seen
                    if not seen:
                        log.info("First %s input from %s", kind, topic)
                        seen = True
                    raw = message_to_ordereddict(msg)
                    value = dict(raw)
                    if kind == "rtk_status":
                        stamp = msg.header.stamp
                        age = (self.node.get_clock().now().nanoseconds
                               - stamp.sec * 1_000_000_000 - stamp.nanosec) / 1e9
                        # Keep the numeric grades used by existing map recordings.
                        quality = {msg.STATE_RTK_FIXED: 4, msg.STATE_RTK_FLOAT: 5,
                                   msg.STATE_DGPS: 2}.get(msg.state)
                        value = {
                            "receiver_quality": quality if msg.fix_stamp_valid and age >= -.1 else None,
                            "fix_age_s": msg.fix_age_s + max(0., age) if msg.fix_age_s >= 0 else None,
                            "measurement_age_s": msg.measurement_age_s + max(0., age) if msg.measurement_age_s >= 0 else None,
                            "raw_message": raw,
                        }
                    elif kind == "localization":
                        try:
                            value = json.loads(raw["data"])
                            if not isinstance(value, dict):
                                raise ValueError("Localization status must contain an object")
                            stamp = value.get('status_stamp_s')
                            age = self.node.get_clock().now().nanoseconds/1e9-stamp if type(stamp) in (int,float) else float('inf')
                            if not math.isfinite(age) or age < -.1 or age > self.mapping.config['input_timeout_s']:
                                value['ready'] = False
                                value['estimate_valid'] = False
                                value['capture_ready'] = False
                                value['capture_block_reason'] = 'localization_status_stale'
                            elif type(value.get('pose_age_s')) in (int,float):
                                value['pose_age_s'] += max(0.,age)
                        except (ValueError, KeyError) as error:
                            value = {"raw_message": raw, "error": str(error)}
                    elif kind == "gait":
                        try:
                            if gait.get("contract") == CHASSIS_STATUS:
                                value = chassis_feedback(raw["data"])
                            else:
                                value = {"code": feedback_value(raw, gait["field"]), "raw_message": raw}
                        except (ValueError, TypeError, KeyError) as error:
                            value = {"code": None, "raw_message": raw, "error": str(error)}
                    self.mapping.observe(kind, value, topic)
                return receive

            for kind, topic, msg_type in (
                ("localization", localization, "std_msgs/msg/String"),
                ("fix", fix, "sensor_msgs/msg/NavSatFix"),
                ("rtk_status", status, "gnss/msg/GnssStatus"),
                ("gait", gait_topic, gait.get("msg_type")),
            ):
                if topic is None or (kind == "gait" and wheeled):
                    continue
                self.node.create_subscription(get_message(msg_type), topic, callback(kind, topic), qos)
            lifecycle_topic = self.config.get("lifecycle_topic", "/robonix/outdoor_map/lifecycle")
            publisher = self.node.create_publisher(MapLifecycle, lifecycle_topic,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.provider.declare_ros2_topic("robonix/service/map/lifecycle", lifecycle_topic, qos="transient_local")

            def publish(state):
                publisher.publish(MapLifecycle(**state))
            self.mapping.on_lifecycle = publish
            publish(self.mapping.lifecycle())
            def spin():
                # Bound the wait so late publishers and shutdown cannot leave the input thread asleep.
                while not self.stopping.is_set() and self.context.ok():
                    self.executor.spin_once(timeout_sec=.2)
            self.thread = threading.Thread(target=spin, daemon=True)
            self.thread.start()
        except Exception:
            self.close()
            raise

    def close(self):
        self.stopping.set()
        self.mapping.on_lifecycle = None
        if self.executor:
            self.executor.shutdown(timeout_sec=2)
        if self.thread:
            self.thread.join(timeout=2)
        if self.node:
            self.node.destroy_node()
        if self.context and self.context.ok():
            self.context.shutdown()
        for channel in self.channels:
            channel.close()
        self.channels = []
        self.node = self.executor = self.thread = self.context = None
