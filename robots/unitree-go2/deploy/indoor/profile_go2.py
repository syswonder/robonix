"""Render an isolated, site-local Robonix deployment without starting any process."""

import argparse
import json
import os
import sys
import tempfile
from pathlib import Path

import yaml
from paths import home, map_id

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "primitives/go2_chassis"))
from go2_chassis.runtime_config import normalize_config
from go2_chassis.staged_nav2_permit import STAGED_NAV2_ACK

sys.path.pop(0)


def render(folder, kind, interface, mid="", supervised=False, client=False):
    if kind not in ("mapping", "continue", "navigation", "prebuild"):
        raise ValueError("Unsupported indoor profile")
    if kind in ("navigation", "continue"):
        map_id(mid)
    elif mid:
        raise ValueError(f"{kind} does not take a map ID")
    if supervised and kind != "navigation":
        raise ValueError("Only navigation can use the supervised chassis")
    settings = yaml.safe_load((HERE / "settings.yaml").read_text())
    chassis = settings["go2_chassis"]
    sensors = settings["go2_sensors"]
    mapping = settings["mapping"]
    sources = home() / "services"
    core = sources / "robonix"
    packages = core / "robots/unitree-go2/primitives"
    storage = home() / "state"
    for d in ("maps", "checkpoints", "runtime-db"):
        (storage / d).mkdir(mode=0o700, parents=True, exist_ok=True)
    # /tmp is bound to a fresh per-session directory by run.sh.
    chassis.update(
        network_interface=interface,
        ipc_socket="/tmp/indoor/base.sock",
        allow_motion=False,
        operator_present=False,
        safety_ack="",
    )
    sensors.update(network_interface=interface, camera_ipc_socket="/tmp/indoor/cam.sock")
    env = dict(
        ROBONIX_ATLAS="127.0.0.1:50051",
        ROBONIX_PROVIDER_BIND_HOST="127.0.0.1",
        ROBONIX_ADVERTISE_HOST="127.0.0.1",
        ROBONIX_SOURCE_PATH=str(core),
        ROBONIX_DEPLOY_DIR=str(ROOT),
        ROBONIX_NAV2_FORCE="native",
        ROBONIX_MAPPING_FORCE="native",
        ROBONIX_VELOCITY_OUTPUT_TOPIC=chassis["twist_in_topic"],
        RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
        UNITREE_ROS2_SETUP=str(ROOT / "rbnx-build/unitree_ros2/install/setup.bash"),
        MAPPING_WEBUI_HOST="127.0.0.1",
        MAPPING_WEBUI_PORT="8091",
        MAPPING_ENABLE_VIZ="false",
        MAPPING_LASER_OFFSET_XY="0 0",
        MAPPING_SCAN_TOPIC="/scanner/scan",
        MAPPING_MAPS_DIR=str(storage / "maps"),
        MAPPING_RUNTIME_DB_DIR=str(storage / "runtime-db"),
        MAPPING_CHECKPOINT_DIR=str(storage / "checkpoints"),
        MAPPING_RESOLVED_DIR="/tmp",
        GO2_NETWORK_INTERFACE=interface,
        GO2_SDK_SOCKET=chassis["ipc_socket"],
        GO2_TIMESTAMP_CORRECTION_PROFILE=chassis["motion_profile"],
        GO2_TIMESTAMP_PRIVATE_LIDAR_ODOM=chassis["external_odom_topic"],
        GO2_TIMESTAMP_DISCIPLINE_PROFILE="motion",
        GO2_CLOUD_RELAY_PROFILE="motion",
        GO2_MOTION_PROFILE=chassis["motion_profile"],
        GO2_MAP_EDITOR_MODE="builtin",
        GO2_D435I_PROFILE="workstation-full-nomotion-corrected-d435i-preview-v1",
        GO2_ALLOW_MOTION="0",
        GO2_OPERATOR_PRESENT="0",
        GO2_SAFETY_ACK="",
        GO2_INDOOR_HOLD_ZERO="0",
        GO2_STAGED_NAV2_RUNTIME_ACK="",
        GO2_ALLOWED_MODES=os.environ.get("GO2_ALLOWED_MODES", ""),
        GO2_ALLOWED_STATE_MARKERS=os.environ.get("GO2_ALLOWED_STATE_MARKERS", ""),
    )
    if supervised:
        for name in (
            "GO2_ALLOW_MOTION",
            "GO2_OPERATOR_PRESENT",
            "GO2_SAFETY_ACK",
            "GO2_STAGED_NAV2_RUNTIME_ACK",
        ):
            env[name] = os.environ.get(name, "")
        if (
            env["GO2_ALLOW_MOTION"] != "1"
            or env["GO2_OPERATOR_PRESENT"] != "1"
            or env["GO2_STAGED_NAV2_RUNTIME_ACK"] != STAGED_NAV2_ACK
        ):
            raise ValueError(
                "Missing attended navigation acknowledgement. See deploy/indoor/README.md"
            )
        chassis.update(
            allow_motion=True,
            operator_present=True,
            safety_ack=env["GO2_SAFETY_ACK"],
            max_linear_x_mps=0.30,
            state_timeout_s=1.0,
            external_odom_timeout_s=1.0,
            allow_passive_state_marker_transitions=False,
            allow_motion_state_marker_transitions=True,
        )
        env["GO2_INDOOR_HOLD_ZERO"] = "1"
        gait = os.environ.get("GO2_INDOOR_CLASSIC_WALK", "auto")
        if gait not in ("auto", "manual"):
            raise ValueError("GO2_INDOOR_CLASSIC_WALK must be auto or manual")
        if gait == "auto":
            chassis["prepare_classic_walk"] = True
    else:
        chassis["allow_passive_state_marker_transitions"] = (
            len(env["GO2_ALLOWED_STATE_MARKERS"].split(",")) >= 2
        )
    normalize_config(chassis, env, packages / "go2_chassis")

    if kind == "continue":
        mapping.update(mapping_base_map_id=mid)
    if kind == "navigation":
        mapping.update(map_mode="localization", map_id=mid)
        env.update(
            GO2_FIXED_GRID_TRACKING="amcl",
            GO2_GRID_SAMPLING="denser",
            MAPPING_WEBUI_MAP_TOPIC="/robonix/map/navigation_grid",
            MAPPING_WEBUI_MAP_ID=mid,
        )

    def package(name, path, manifest="package_manifest.indoor.yaml"):
        spec = dict(name=name, path=str(path))
        if name in settings:
            spec["config"] = settings[name]
        if manifest:
            spec["manifest"] = manifest
        return spec

    native = "package_manifest.indoor.yaml"
    services = [
        package("pcld2lscan", sources / "service-pcld2lscan-rbnx"),
        package("mapping", core / "services/mapping", native),
    ]
    if kind in ("navigation", "prebuild"):
        params = folder / "nav2.go2.yaml"
        xml = ROOT / "config/navigate_through_poses.xml"
        text = (
            (HERE / "nav2.yaml")
            .read_text()
            .replace("__ROBONIX_BT_THROUGH_POSES_XML__", json.dumps(str(xml)))
        )
        params.write_text(text)
        (folder / "nav-traces").mkdir(mode=0o700)
        settings["nav2"].update(
            params_file=str(params),
            bt_xml_file=str(ROOT / "config/navigate.xml"),
            trajectory_log_dir=str(folder / "nav-traces"),
        )
        services.append(package("nav2", core / "services/navigation", native))
    services.append(package("client_gateway", core / "services/client_gateway", None))
    manifest = dict(
        manifestVersion=1,
        name="go2-indoor-" + kind,
        system=dict(
            atlas=dict(listen=env["ROBONIX_ATLAS"], log="info"),
            soma=dict(
                listen="127.0.0.1:50091",
                provider_id="soma",
                robot_yaml=str(ROOT / "soma.yaml"),
                log="info",
            ),
        ),
        service=services,
        primitive=[
            package("go2_chassis", packages / "go2_chassis"),
            package("go2_sensors", packages / "go2_sensors"),
            package(
                "robot_description", core / "primitives/description/robot_description",
                "package_manifest.native.yaml",
            ),
        ],
        env=env,
    )

    if client:
        if kind not in ("prebuild", "navigation"):
            raise ValueError("--client is for indoor navigation")
        manifest["system"]["liaison"] = dict(listen="127.0.0.1:50081")
        # Client consumes Soma health and the module stream. The indoor Pilot
        # provides navigation, not the generic Pilot/Executor health contracts.
        # Previously built Client deployments can still run without Vitals.
        if os.access(home() / "bin/robonix-vitals", os.X_OK):
            manifest["system"]["vitals"] = dict(
                listen="127.0.0.1:50093",
                expected_modules=[dict(module_id="vitals", policy="required", ttl_ms=0)],
            )
        # Client owns the workstation microphone. The ROS deployment only
        # sees the reverse audio bridge on the loopback interface.
        manifest["primitive"].append(
            dict(
                name="audio_client_bridge",
                path=str(core / "primitives/audio/client_bridge"),
                config=dict(transport="reverse", listen_host="127.0.0.1", listen_port=60002),
            )
        )
        services.append(
            dict(
                name="speech",
                path=str(core / "services/speech"),
                config=dict(
                    speech_backend="custom",
                    speech_asr_stream_backend_class="__main__:SherpaStreamingBackend",
                    disable_whisper=True,
                    sherpa_asr_threads=2,
                    sherpa_asr_provider="cpu",
                    default_speaker_provider_id="audio_client_bridge",
                ),
            )
        )
        env.update(
            GO2_INDOOR_HOME=str(home()),
            GO2_INDOOR_LOCAL_ASR="1",
            SPEECH_BACKEND="custom",
            ROBONIX_PILOT_PROVIDER_ID="indoor_pilot",
            RBNX_RUNTIME_PYTHON=os.environ.get(
                "RBNX_RUNTIME_PYTHON", str(home() / "python/bin/python3")
            ),
        )
        pilot = folder / "indoor_pilot"
        pilot.mkdir()
        (pilot / "package_manifest.yaml").write_bytes((HERE / "pilot_manifest.yaml").read_bytes())
        services.append(
            dict(name="indoor_pilot", path=str(pilot), config=dict(map_id=mid, execute=supervised))
        )
    return manifest


def main():
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=["prebuild", "mapping", "continue", "navigation"])
    parser.add_argument("map", nargs="?", default="")
    parser.add_argument(
        "--supervised", action="store_true", help="Navigation only. No automatic arm or goal."
    )
    parser.add_argument("--client", action="store_true")
    args = parser.parse_args()
    interface = "lo" if args.kind == "prebuild" else os.environ["GO2_NETWORK_INTERFACE"]
    runs = home() / "runs"
    runs.mkdir(mode=0o700, parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(dir=runs, prefix=args.kind + "-"))
    try:
        cfg = render(folder, args.kind, interface, args.map, args.supervised, args.client)
    except ValueError as exc:
        parser.error(str(exc))
    (folder / "robonix_manifest.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    print(folder)


if __name__ == "__main__":
    main()
