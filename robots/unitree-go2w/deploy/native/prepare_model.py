#!/usr/bin/env python3
"""Prepare the pinned official Go2-W wheel model and native Soma description."""
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
import yaml

root = Path(__file__).resolve().parents[2]
source = root / "rbnx-build/native/vendor-model/go2w"
if not (source / "source.json").is_file():
    raise SystemExit("Run python3 deploy/native/fetch_go2w_model.py first.")
output = root / "rbnx-build/native/model-go2w"
output.mkdir(parents=True, exist_ok=True)
shutil.copytree(source / "dae", output / "dae", dirs_exist_ok=True)
shutil.copy2(source / "LICENSE.unitree", output / "LICENSE.unitree")
shutil.copy2(source / "source.json", output / "source.json")
urdf = (source / "urdf/go2w_description.urdf").read_text()
urdf = urdf.replace("package://go2w_description/", "")
document = ET.fromstring(urdf)
wheel_joints = [joint for joint in document.findall("joint")
                if joint.get("type") == "continuous"]
if len(wheel_joints) != 4:
    raise SystemExit("The Go2-W model must retain its four continuous wheel joints.")
for mesh in document.findall(".//mesh"):
    if not (output / mesh.get("filename")).is_file():
        raise SystemExit("Missing official Go2-W model asset: " + mesh.get("filename"))
(output / "go2w_description.urdf").write_text(urdf)
base = {"id": "base", "type": "mobile_base", "urdf_link": "base"}
body = {
    "urdf": {"path": str(output / "go2w_description.urdf"),
             "root_link": "base", "model_name": "unitree_go2w"},
    "robot": {"id": "unitree_go2w_01", "display_name": "Unitree Go2-W",
              "family": "wheeled_legged_robot", "root_part": "base", "exports": []},
}
parts = [
    {"id": "onboard_lidar", "type": "lidar_3d", "urdf_link": "utlidar_lidar"},
    {"id": "onboard_imu", "type": "imu", "urdf_link": "imu"},
    {"id": "front_camera", "type": "rgb_camera", "urdf_link": "front_camera"},
    {"id": "battery", "type": "battery"},
]
base["exports"] = [{"provider_id": "go2w_native", "capabilities": [
    {"path": "robonix/primitive/health/stream", "description": "Live battery and sensor freshness."},
]}]
motion_package = yaml.safe_load(
    (root / "primitives/go2w_chassis_motion/package_manifest.yaml").read_text())
base["exports"].append({
    "provider_id": "go2w_chassis_motion",
    "capabilities": [{"path": capability["name"]}
                     for capability in motion_package["capabilities"]],
})
for part in parts:
    if part.get("urdf_link") not in {link.get("name") for link in document.findall("link")}:
        part.pop("urdf_link", None)
    contract = {
        "onboard_lidar": "robonix/primitive/lidar/lidar3d",
        "onboard_imu": "robonix/primitive/imu/imu",
        "front_camera": "robonix/primitive/camera/rgb",
        "battery": "robonix/primitive/health/stream",
    }.get(part["id"])
    if contract:
        part["exports"] = [{"provider_id": "go2w_native", "capabilities": [
            {"path": contract, "description": "Native Foxy measured sensor input."},
        ]}]
for joint in wheel_joints:
    parts.append({"id": joint.find("child").get("link"), "type": "wheel",
                  "urdf_link": joint.find("child").get("link"),
                  "urdf_joint": joint.get("name"), "exports": []})
# The released Client treats a component whose local id is exactly "body" as
# the robot root. Sensors nested under that part are shown as body/FR_foot,
# while Soma keeps body/base/body/FR_foot and the health signals never match.
base["components"] = []
body["robot"]["components"] = [base, *parts]
body["description"] = {
    "summary": "Go2-W native Ubuntu 20.04 / Foxy telemetry with an official static wheel model.",
    "can_do": ["Read current camera, MID-360 cloud, IMU and battery state.",
               "Provide bounded chassis primitives after explicit human enable."],
    "cannot_do": ["Build maps or navigate autonomously; use low-level joint or wheel commands."],
    "notes": [
        "Camera intrinsics and body-to-sensor transforms remain unverified.",
        "Odometry is monitored only: /dog_odom currently has an invalid zero quaternion.",
        "Headerless battery/Sport state use receipt freshness, not invented source timestamps.",
        "Original UniLiDAR clock offset is not corrected or hidden.",
        "The official Go2-W model is nominal static geometry, not measured extrinsics or live joints.",
        "Wheel/leg motion, lateral traction and posture completion still require physical acceptance.",
    ],
}
(output.parent / "soma.yaml").write_text(yaml.safe_dump(body, sort_keys=False))
print("Native Go2-W model prepared with four continuous wheel joints:", output)
