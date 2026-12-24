"""ROS 2 Humble bridge for a CP2102-connected WIT standard-protocol IMU."""

import time
import json
import threading
import uuid
from rclpy.time import Time

import rclpy
from rclpy.node import Node
from imu.msg import CompassHeading
from sensor_msgs.msg import FluidPressure, Imu
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Float64, String
import serial
from serial.tools import list_ports

from .protocol import FrameParser, decode_frame, quaternion_from_rpy


class WitImuNode(Node):
    def __init__(self):
        super().__init__("wit_10axis")
        self.declare_parameter("port", "auto")
        self.declare_parameter("baud", 9600)
        self.declare_parameter("frame_id", "wit_10axis_link")
        self.declare_parameter("vendor_id", 0x10C4)
        self.declare_parameter("product_id", 0xEA60)
        self.port_name = self.get_parameter("port").value
        self.baud = int(self.get_parameter("baud").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.vid = int(self.get_parameter("vendor_id").value)
        self.pid = int(self.get_parameter("product_id").value)
        self.imu_pub = self.create_publisher(Imu, "/wit_10axis/data", 10)
        self.inertial_pub = self.create_publisher(Imu, "/wit_10axis/inertial", 500)
        self.gyro_pub = self.create_publisher(Vector3Stamped, "/wit_10axis/angular_velocity", 10)
        self.mag_pub = self.create_publisher(Vector3Stamped, "/wit_10axis/magnetic_raw", 10)
        self.compass_pub = self.create_publisher(CompassHeading, "/wit_10axis/compass", 10)
        self.pressure_pub = self.create_publisher(FluidPressure, "/wit_10axis/pressure", 10)
        self.altitude_pub = self.create_publisher(Float64, "/wit_10axis/barometric_altitude", 10)
        self.status_pub = self.create_publisher(String, "/wit_10axis/status", 10)
        self.parser = FrameParser()
        self.port = None
        self.last_attempt = 0.0
        self.last_warning = 0.0
        self.accel = None
        self.gyro = None
        self.accel_stamp_s = self.gyro_stamp_s = None
        self.used_accel_at = None
        self.last_frame_ns = 0
        self.generation = uuid.uuid4().hex
        self.accel_at = 0.; self.gyro_at = 0.; self.last_imu_at = 0.
        self.last_pressure_at = 0.; self.last_mag_at = 0.
        self.total = {"imu": 0, "mag": 0, "pressure": 0, "inertial": 0}
        self.started = time.monotonic()
        self.received = {"imu": 0, "mag": 0, "pressure": 0}
        self.stopping = threading.Event()
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.create_timer(10.0, self.log_status)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(f"WIT IMU ready: port={self.port_name}, baud={self.baud}; waiting for serial device")

    def find_port(self):
        if self.port_name != "auto":
            return self.port_name
        matches = [p.device for p in list_ports.comports() if p.vid == self.vid and p.pid == self.pid]
        if len(matches) == 1:
            return matches[0]
        if len(matches) > 1:
            self.warn_limited(f"Found {len(matches)} matching CP210x ports; set the port parameter explicitly")
        return None

    def warn_limited(self, message):
        now = time.monotonic()
        if now - self.last_warning >= 10.0:
            self.get_logger().warn(message)
            self.last_warning = now

    def connect(self):
        now = time.monotonic()
        if now - self.last_attempt < 2.0:
            return
        self.last_attempt = now
        path = self.find_port()
        if not path:
            self.warn_limited(f"No USB serial device with {self.vid:04x}:{self.pid:04x}; still waiting")
            return
        try:
            self.port = serial.Serial(path, baudrate=self.baud, timeout=.01, exclusive=True)
        except (OSError, serial.SerialException) as exc:
            self.warn_limited(f"Cannot open {path}: {exc}")
            return
        self.generation = uuid.uuid4().hex
        self.used_accel_at = None
        self.parser = FrameParser()
        self.accel = None; self.gyro = None
        self.accel_at = self.gyro_at = self.last_imu_at = 0.
        self.last_pressure_at = self.last_mag_at = 0.
        self.get_logger().info(f"Opened {path} at {self.baud} baud")

    def read_loop(self):
        while not self.stopping.is_set():
            self.poll()
            if self.port is None:
                self.stopping.wait(.05)

    def poll(self):
        if self.port is None:
            self.connect()
            return
        try:
            data = self.port.read(min(max(self.port.in_waiting, 1), 4096))
        except (OSError, serial.SerialException) as exc:
            self.get_logger().warn(f"Serial disconnected: {exc}; retrying")
            self.port.close()
            self.port = None
            self.accel = None; self.gyro = None
            return
        frames = self.parser.feed(data)
        received_ns = self.get_clock().now().nanoseconds
        received_mono = time.monotonic()
        # Backdate a serial batch by transmission duration, never by a claimed
        # device acquisition clock. Keep duplicate ROS timestamps out of the stream.
        wire_ns = int(11*10/self.baud*1e9)
        for index, (kind, payload) in enumerate(frames):
            stamp_ns = max(self.last_frame_ns+1, received_ns-(len(frames)-1-index)*wire_ns)
            self.last_frame_ns = stamp_ns
            frame_stamp = Time(nanoseconds=stamp_ns).to_msg()
            frame_at = received_mono-(received_ns-stamp_ns)/1e9
            label, value = decode_frame(kind, payload)
            if label == "acceleration_mps2":
                self.accel = value
                self.accel_at = frame_at
                self.accel_stamp_s = stamp_ns/1e9
            elif label == "angular_velocity_radps":
                self.gyro = value
                self.gyro_at = frame_at
                self.gyro_stamp_s = stamp_ns/1e9
                msg = Vector3Stamped()
                msg.header.stamp = frame_stamp
                msg.header.frame_id = self.frame_id
                msg.vector.x, msg.vector.y, msg.vector.z = map(float, value)
                self.gyro_pub.publish(msg)
                if self.accel is not None and 0 <= self.gyro_at-self.accel_at <= .02 and self.used_accel_at != self.accel_at:
                    raw = Imu()
                    raw.header = msg.header
                    raw.orientation_covariance[0] = -1.
                    raw.angular_velocity = msg.vector
                    raw.linear_acceleration.x, raw.linear_acceleration.y, raw.linear_acceleration.z = self.accel
                    self.inertial_pub.publish(raw)
                    self.used_accel_at = self.accel_at
                    self.total['inertial'] += 1
            elif label == "rpy_rad":
                if self.last_mag_at and 0 <= frame_at - self.last_mag_at <= 1.5:
                    self.publish_compass(value[2], frame_stamp)
                if (self.accel is not None and self.gyro is not None
                        and time.monotonic() - min(self.accel_at, self.gyro_at) < .25):
                    self.publish_imu(value, frame_stamp)
            elif label == "magnetic_raw_lsb":
                msg = Vector3Stamped()
                msg.header.stamp = frame_stamp
                msg.header.frame_id = self.frame_id
                msg.vector.x, msg.vector.y, msg.vector.z = map(float, value)
                self.mag_pub.publish(msg)
                self.received["mag"] += 1
                self.total['mag'] += 1; self.last_mag_at = frame_at
            elif label == "barometer":
                pressure_pa, altitude_m = value
                if pressure_pa > 0:
                    msg = FluidPressure()
                    msg.header.stamp = frame_stamp
                    msg.header.frame_id = self.frame_id
                    msg.fluid_pressure = pressure_pa
                    self.pressure_pub.publish(msg)
                    self.altitude_pub.publish(Float64(data=altitude_m))
                    self.received["pressure"] += 1
                    self.total['pressure'] += 1; self.last_pressure_at = time.monotonic()

    def publish_compass(self, yaw, frame_stamp):
        msg = CompassHeading()
        msg.header.stamp = frame_stamp
        msg.header.frame_id = self.frame_id
        msg.heading_rad = yaw
        msg.reference = CompassHeading.REFERENCE_DEVICE
        msg.variance_rad2 = float("nan")
        self.compass_pub.publish(msg)

    def publish_imu(self, rpy, frame_stamp):
        msg = Imu()
        msg.header.stamp = frame_stamp
        msg.header.frame_id = self.frame_id
        q = quaternion_from_rpy(*rpy)
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = self.accel
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = self.gyro
        self.imu_pub.publish(msg)
        self.received["imu"] += 1
        self.total['imu'] += 1; self.last_imu_at = time.monotonic()

    def publish_status(self):
        now = time.monotonic()
        age = lambda t: now-t if t else None
        self.status_pub.publish(String(data=json.dumps(dict(
            serial_connected=self.port is not None, port=self.port.port if self.port else self.port_name,
            baud=self.baud, frame_id=self.frame_id, timestamp_source='HOST_SERIAL_RECEIVE',
            generation=self.generation, inertial_pair_max_skew_s=.02,
            latest_acceleration_stamp_s=self.accel_stamp_s, latest_gyro_stamp_s=self.gyro_stamp_s,
            inertial_timestamps='HOST_RECEIVE_SERIAL_BATCH_BACKDATED',
            imu_age_s=age(self.last_imu_at), gyro_age_s=age(self.gyro_at), magnetic_age_s=age(self.last_mag_at), pressure_age_s=age(self.last_pressure_at),
            valid=bool(self.last_imu_at and now-self.last_imu_at < 3.0),
            counts=self.total, checksum_errors=self.parser.bad_checksum,
            orientation_reference='SENSOR_INTERNAL_UNALIGNED', geographic_heading_valid=False,
            covariance_known=False), allow_nan=False)))

    def log_status(self):
        self.get_logger().info(
            f"10 s totals: imu={self.received['imu']}, mag={self.received['mag']}, "
            f"pressure={self.received['pressure']}, checksum_errors={self.parser.bad_checksum}")
        self.received = {"imu": 0, "mag": 0, "pressure": 0}

    def destroy_node(self):
        self.stopping.set()
        self.reader.join(timeout=1.)
        if self.port is not None:
            self.port.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = WitImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
