"""Robonix lifecycle for the S10 command translator and native-domain watchdog."""

import fcntl
from ipaddress import IPv4Address
import logging
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading

from .chassis_status import MODES, NAV_GAITS
from robonix_api import Err, Ok, Primitive
from robonix_api.spawn import SpawnRegistry

chassis = Primitive(
    id=os.environ.get("RBNX_INSTANCE_NAME", "lynx_chassis"),
    namespace="robonix/primitive/chassis",
)
children = SpawnRegistry()
processes = []
stopping = threading.Event()
monitor = None
device_lock = None
settings = None
operator_lock = threading.Lock()


def watch():
    while not stopping.wait(0.2):
        if any(process.poll() is not None for process in processes):
            logging.error("Chassis helper exited; stopping this primitive")
            os.kill(os.getpid(), signal.SIGTERM)
            return


@chassis.on_deactivate
@chassis.on_shutdown
def shutdown():
    global monitor, device_lock
    stopping.set()
    if monitor is not None:
        monitor.join(timeout=1)
        monitor = None
    with operator_lock:
        children.shutdown_all()
        processes.clear()
    if device_lock is not None:
        device_lock.close()
        device_lock = None
    return Ok()


@chassis.on_init
def init(config):
    global settings
    if processes:
        return Err("Deactivate the chassis primitive before changing its configuration")
    settings = None
    try:
        linear = config.get("max_speed_mps", .4)
        angular = config.get("max_angular_speed_rps", .4)
        if not (type(linear) in (float, int) and 0 < linear <= 1.
                and type(angular) in (float, int) and 0 < angular <= .4):
            raise ValueError("Invalid chassis velocity limits")
        motion = config.get("allow_motion", False)
        gait = config.get("allow_gait", False)
        if type(motion) is not bool or type(gait) is not bool:
            raise ValueError("allow_motion and allow_gait must be boolean")
        manual = config.get('allow_manual', False)
        if type(manual) is not bool or (manual and (not motion or
                os.environ.get('ROBONIX_PROVIDER_BIND_HOST') != '127.0.0.1')):
            raise ValueError('Manual controls require armed motion and a loopback-only provider')
        if gait and not motion:
            raise ValueError("Gait output requires motion output")
        native = int(config.get("robot_domain_id", 0))
        private = int(os.environ.get("ROS_DOMAIN_ID", "80"))
        if not 0 <= native <= 232 or not 0 <= private <= 232 or native == private:
            raise ValueError("Robot and service ROS domains must be valid and distinct")
        host = config.get("robot_ip")
        if not isinstance(host, str) or not host.strip():
            raise ValueError("robot_ip is required")
        host = str(IPv4Address(host))
        port = int(config.get("robot_port", 30004))
        if not host or not 1 <= port <= 65535:
            raise ValueError("Invalid robot address")
        chassis.declare_ros2_topic(
            "robonix/primitive/chassis/twist_in", "/cmd_vel", qos="reliable"
        )
        chassis.declare_ros2_topic(
            "robonix/primitive/chassis/status", "/outdoor/chassis_state", qos="reliable"
        )
        chassis.declare_ros2_topic(
            "robonix/primitive/chassis/diagnostics", "/outdoor/chassis_diagnostics", qos="reliable"
        )
        if gait:
            chassis.declare_ros2_topic(
                "robonix/primitive/chassis/gait_in",
                "/outdoor/gait_name",
                qos="reliable",
            )
        settings = {
            "native": native,
            "run_dir": config.get("run_dir", "rbnx-build/chassis"),
            "env": {
                "LYNX_LINEAR_CEILING": str(linear),
                "LYNX_ANGULAR_CEILING": str(angular),
                "LYNX_ALLOW_MANUAL": "1" if manual else "0",
                "LYNX_ALLOW_MOTION": "1" if motion else "0",
                "LYNX_ALLOW_GAIT": "1" if gait else "0",
                "ROS_DOMAIN_ID": str(private),
                "LYNX_ROBOT_DOMAIN_ID": str(native),
                "LYNX_ROBOT_IP": host,
                "LYNX_ROBOT_PORT": str(port),
            },
        }
        return Ok()
    except Exception as error:
        return Err(str(error))


@chassis.on_activate
def activate():
    global monitor, device_lock
    if settings is None:
        return Err("Initialize the chassis configuration first")
    if processes:
        return Ok()
    try:
        device_lock = open(
            f"/tmp/robonix-lynx-chassis-{os.getuid()}-{settings['native']}.lock", "a"
        )
        fcntl.flock(device_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run = Path(settings["run_dir"])
        stopping.clear()
        # Separate processes preserve the native zero-command watchdog if translation fails.
        for module in ("domain_bridge", "velocity_bridge"):
            processes.append(
                children.spawn(
                    [sys.executable, "-m", "lynx_chassis." + module],
                    env=settings["env"],
                    log_path=run / (module + ".log"),
                )
            )
        monitor = threading.Thread(target=watch, daemon=True)
        monitor.start()
        return Ok()
    except Exception as error:
        shutdown()
        return Err(str(error))


def operator_request(action, value, response):
    if not operator_lock.acquire(blocking=False):
        return response(confirmed=False, detail='Chassis control already in progress')
    try:
        if (not settings or settings['env']['LYNX_ALLOW_MANUAL'] != '1' or stopping.is_set()
                or len(processes) != 2 or any(p.poll() is not None for p in processes)):
            return response(confirmed=False, detail='Manual chassis control unavailable')
        if action == 'mode' and value in MODES:
            args = ['--mode', str(MODES[value])]
        elif action == 'gait' and value in NAV_GAITS and settings['env']['LYNX_ALLOW_GAIT'] == '1':
            args = ['--gait', value]
        elif action == 'posture' and value in ('stand', 'crouch'):
            args = ['--' + value]
        else:
            return response(confirmed=False, detail='Unsupported chassis request')
        result = subprocess.run([sys.executable, '-m', 'lynx_chassis.prepare', *args, '--timeout', '8'],
                                env={**os.environ, **settings['env']}, capture_output=True, timeout=10)
        ok = result.returncode == 0 and not stopping.is_set()
        return response(confirmed=ok, detail='Confirmed' if ok else 'Chassis did not confirm the request')
    except (OSError, subprocess.TimeoutExpired):
        return response(confirmed=False, detail='Chassis command failed or timed out')
    finally:
        operator_lock.release()


@chassis.grpc('robonix/primitive/chassis/set_mode')
def set_mode(req):
    from chassis_pb2 import SetMode_Response
    return operator_request('mode', req.value, SetMode_Response)


@chassis.grpc('robonix/primitive/quadruped/posture')
def set_posture(req):
    from quadruped_pb2 import SetPosture_Response
    return operator_request('posture', req.posture_name, lambda confirmed, detail:
                            SetPosture_Response(success=confirmed, message=detail))


@chassis.grpc('robonix/primitive/chassis/set_gait')
def set_gait(req):
    from chassis_pb2 import SetGait_Response
    return operator_request('gait', req.value, SetGait_Response)


if __name__ == "__main__":
    chassis.run()
