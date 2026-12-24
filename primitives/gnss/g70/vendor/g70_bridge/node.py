"""Single serial owner: RTCM input + checked NMEA output; never publishes odom or TF."""
import json,math,os,threading,time
from pathlib import Path
import yaml,serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix,NavSatStatus
from std_msgs.msg import Header
from gnss.msg import GnssStatus
from .protocol import gga, checked_nmea, MeasurementCache, utc_seconds
from geometry_msgs.msg import TwistStamped
from .ntrip import NtripWorker
from .ubx import PvtDecoder
from .status import FixSample, ReceiverEpoch, VelocitySample, populate_status

def load_config(path):
    path=Path(path).resolve();cfg=yaml.safe_load(path.read_text())
    n=cfg['ntrip'];secret=os.environ.get('NTRIP_PASSWORD')
    if secret is None and n.get('password_file'):
        p=path.parent/n['password_file']
        if p.exists():
            if p.stat().st_mode&0o077:raise ValueError('Password file must have mode 600')
            secret=p.read_text().rstrip('\r\n')
    if secret=='' and not n.get('allow_empty_password',False):secret=None
    return cfg,secret

def fix_message(data,header,sigma=None):
    msg=NavSatFix();msg.header=header
    valid=data is not None and data['valid']
    msg.status.status=(NavSatStatus.STATUS_GBAS_FIX if data['quality'] in (2,4,5) else NavSatStatus.STATUS_FIX) if valid else NavSatStatus.STATUS_NO_FIX
    # GNGGA does not identify which constellations contributed; do not invent service bits.
    msg.status.service=0
    msg.latitude=data['latitude'] if valid else math.nan
    msg.longitude=data['longitude'] if valid else math.nan
    msg.altitude=data['altitude_ellipsoid'] if valid else math.nan
    msg.position_covariance_type=NavSatFix.COVARIANCE_TYPE_UNKNOWN
    if valid and sigma:
        msg.position_covariance[0]=sigma['longitude_sigma_m']**2
        msg.position_covariance[4]=sigma['latitude_sigma_m']**2
        msg.position_covariance[8]=sigma['altitude_sigma_m']**2
        msg.position_covariance_type=NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    return msg

class G70(Node):
    def __init__(self):
        super().__init__('g70_bridge')
        self.declare_parameter('config_file','')
        self.cfg,password=load_config(self.get_parameter('config_file').value)
        self.frame=self.cfg.get('frame_id','gnss_link')
        self.stale=float(self.cfg.get('fix_timeout',3.0))
        self.dev=None;self.lock=threading.Lock();self.buffer=bytearray()
        self.last=None;self.last_time=None;self.latest_gga=None;self.utc=None;self.last_measurement=None
        self.measurements=MeasurementCache();self.fix_stamp=None
        self.last_published_fix = self.last_published_velocity = None
        self.velocity_valid = False
        self.ubx=PvtDecoder();self.pvt=None;self.pvt_at=None
        self.ubx_mode=self.cfg.get("receiver_protocol","nmea")=="ubx_nav_pvt"
        self.epoch = ReceiverEpoch(604_800_000 if self.ubx_mode else 86_400_000)
        self.velocity_pub=self.create_publisher(TwistStamped,'/gps/velocity',10)
        self.bad_nmea=0;self.serial_state='DISCONNECTED';self.serial_error='';self.next_open=0.
        self.fix_pub=self.create_publisher(NavSatFix,'/gps/fix',10)
        self.gnss_status_pub=self.create_publisher(GnssStatus,'/gps/rtk_status',10)
        self.worker=NtripWorker(self.cfg['ntrip'],password,self.fresh_gga,self.write_rtcm)
        self.worker.start()
        self.timer=self.create_timer(.02,self.read_serial)
        self.status_timer=self.create_timer(.5,self.publish_status)
        self.last_print=0.
        if not self.cfg['serial'].get('port'):
            self.get_logger().warn('Serial port not configured; use inspect.sh then set config/g70.yaml serial.port')
        if password is None:self.get_logger().warn('NTRIP password not configured; GNSS output remains available')
    def fresh_gga(self):
        with self.lock:
            if (self.last and self.last['valid'] and self.dev and self.last_time is not None
                    and time.monotonic()-self.last_time<self.stale
                    and time.monotonic()-self.last_measurement<self.stale):
                return self.latest_gga
        return None
    def disconnect(self,error):
        with self.lock:
            if self.dev:
                try:self.dev.close()
                except OSError:pass
            self.dev=None;self.latest_gga=None;self.last_time=None;self.last=None
            self.last_measurement=None;self.utc=None
        self.measurements=MeasurementCache();self.fix_stamp=None
        self.velocity_valid = False
        self.ubx=PvtDecoder();self.pvt=None;self.pvt_at=None
        self.buffer.clear();self.serial_state='DISCONNECTED';self.serial_error=type(error).__name__+': '+str(error)
        self.next_open=time.monotonic()+3
    def write_rtcm(self,frame):
        try:
            with self.lock:
                if self.dev is None:raise OSError('Serial disconnected')
                count=self.dev.write(frame)
                if count!=len(frame):raise OSError('Partial RTCM serial write')
        except (OSError,serial.SerialException) as e:
            self.disconnect(e);raise OSError('RTCM serial injection failed') from None
    def read_serial(self):
        try:
            if self.dev is None:
                if time.monotonic()<self.next_open:return
                self.next_open=time.monotonic()+3
                port=self.cfg['serial'].get('port')
                if not port:return
                # Explicit port only: never guess a board UART or claim any attached USB device.
                dev=serial.Serial(port,int(self.cfg['serial']['baud']),timeout=0,write_timeout=2,exclusive=True)
                with self.lock:self.dev=dev
                self.serial_state='OPEN';self.serial_error=''
            with self.lock:
                if self.dev is None:return
                data=self.dev.read(min(self.dev.in_waiting,16384))
            if self.ubx_mode:
                for sample in self.ubx.feed(data):self.publish_pvt(sample)
            self.buffer.extend(data)
            while b'\n' in self.buffer:
                line,_,remaining=self.buffer.partition(b'\n');self.buffer=bytearray(remaining)
                start=line.rfind(b'$')
                if start<0:continue
                line=bytes(line[start:]).strip()
                try:
                    checked_nmea(line);parsed=gga(line)
                except (ValueError,UnicodeError,OverflowError):
                    self.bad_nmea+=1;continue
                if self.ubx_mode and parsed is None:continue
                try:
                    kind=self.measurements.feed(line,time.monotonic(),self.get_clock().now().to_msg())
                except ValueError:
                    self.bad_nmea+=1;continue
                if kind=='velocity':
                    v = self.measurements.velocity
                    epoch = self.epoch.unwrap(round(v["epoch_s"] * 1_000))
                    self.publish_velocity(v, self.measurements.velocity_stamp,
                                          self.measurements.velocity_at, epoch)
                elif kind == "invalid_velocity":
                    self.velocity_valid = False
                if parsed is None:
                    if kind=='sigma' and self.last and self.fix_stamp is not None:
                        self.publish_fix(self.last, covariance_only=True)
                    continue
                with self.lock:
                    now=time.monotonic()
                    new_epoch = parsed['utc_time'] != self.utc
                    if new_epoch:
                        self.last_measurement=now
                        if not self.ubx_mode:self.fix_stamp=self.get_clock().now().to_msg()
                    self.utc=parsed['utc_time'];self.last_time=now;self.last=parsed
                    self.latest_gga=line+b'\r\n'
                if not self.ubx_mode and new_epoch:
                    self.publish_fix(parsed)
            if len(self.buffer)>8192:self.buffer.clear()
        except (OSError,serial.SerialException) as e:self.disconnect(e)
    def publish_pvt(self,sample):
        received_at = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        self.pvt, self.pvt_at, self.fix_stamp = sample, received_at, stamp
        sigma={'longitude_sigma_m':sample['hacc_m'],'latitude_sigma_m':sample['hacc_m'],'altitude_sigma_m':sample['vacc_m']}
        epoch = self.epoch.unwrap(sample["tow_ms"])
        self.publish_position(sample, stamp, sigma, received_at, epoch)
        if sample["valid"]:
            self.publish_velocity(sample, stamp, received_at, epoch)
        else:
            self.velocity_valid = False

    def publish_velocity(self, data, stamp, received_at, epoch):
        velocity = TwistStamped()
        velocity.header = Header(stamp=stamp, frame_id="gnss_enu")
        velocity.twist.linear.x = data["east_mps"]
        velocity.twist.linear.y = data["north_mps"]
        self.velocity_pub.publish(velocity)
        self.last_published_velocity = VelocitySample(
            stamp, received_at, epoch, data.get("speed_accuracy_mps", math.nan)
        )
        self.velocity_valid = True

    def publish_position(self, data, stamp, sigma, received_at, epoch=None):
        message = fix_message(data, Header(stamp=stamp, frame_id=self.frame), sigma)
        self.fix_pub.publish(message)
        self.last_published_fix = FixSample(
            stamp, received_at,
            message.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN,
            epoch,
        )

    def publish_fix(self, data, *, covariance_only=False):
        now = time.monotonic()
        if data is None:
            self.publish_position(None, self.get_clock().now().to_msg(), None, now)
            return
        with self.lock:
            stamp, measured_at = self.fix_stamp, self.last_measurement
        if stamp is None or measured_at is None:
            return
        sigma = self.measurements.position_sigma(data["utc_time"], now, self.stale) if data["valid"] else None
        if covariance_only and (sigma is None or now - measured_at >= self.stale):
            return
        epoch = self.epoch.unwrap(round(utc_seconds(data["utc_time"]) * 1_000)) if data["valid"] else None
        self.publish_position(data, stamp, sigma, measured_at, epoch)

    def publish_status(self):
        now=time.monotonic()
        with self.lock:
            data=dict(self.last) if self.last else None
            age=now-self.last_time if self.last_time is not None else None
            measurement_age=now-self.last_measurement if self.last_measurement is not None else None
        if self.ubx_mode:
            solution = self.pvt
            age = measurement_age = now - self.pvt_at if self.pvt_at is not None else None
            differential = bool(solution and solution["valid"] and solution["differential"])
        else:
            solution = data
            differential = bool(data and data["valid"] and data["quality"] in (2, 4, 5))
        fresh = (self.dev is not None and solution is not None
                 and age is not None and 0 <= age < self.stale
                 and measurement_age is not None and 0 <= measurement_age < self.stale)
        state = solution["state"] if fresh else "STALE" if solution else "NO_DATA"
        if fresh and not solution["valid"] and solution["quality"] in (1, 2, 3, 4, 5):
            state = "NO_FIX"
        if differential and state == "SINGLE":
            state = "DGPS"
        if not fresh:
            self.publish_fix(None)
        correction = self.worker.snapshot()
        rt = correction.pop("last_rtcm_monotonic")
        correction["rtcm_age_s"] = None if rt is None else now - rt
        correction["corrections_fresh"] = bool(rt is not None and now - rt < self.cfg["ntrip"].get("stream_timeout", 15))
        telemetry = dict(
            state=state, measurement_age_s=measurement_age,
            serial_state=self.serial_state, serial_error=self.serial_error, ntrip=correction,
            receiver_quality=data["quality"] if data else None,
            satellites=data["satellites"] if data else None,
            hdop=data["hdop"] if data else None,
            differential_age_s=data["differential_age_s"] if data and differential else None,
            utc_time=data["utc_time"] if data else None,
        )
        self.gnss_status_pub.publish(populate_status(
            GnssStatus(), telemetry, self.get_clock().now().to_msg(),
            self.frame, now=time.monotonic(), last_fix=self.last_published_fix,
            last_velocity=self.last_published_velocity, velocity_valid=self.velocity_valid,
            timeout=self.stale,
        ))
        if now-self.last_print>=2:
            self.get_logger().info(json.dumps({**telemetry, "bad_nmea": self.bad_nmea}, allow_nan=False));self.last_print=now
    def close(self):
        self.worker.close();self.disconnect(OSError('stopped'))

def main():
    rclpy.init();node=None
    try:node=G70();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node:node.close();node.destroy_node()
        rclpy.try_shutdown()
