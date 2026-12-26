"""Offline interface check for a local Robonix pick deployment. No device I/O."""
import argparse
import json
import math
from pathlib import Path

import yaml

from deployment_packages import package_path

DEFAULT = Path(__file__).resolve().parents[1] / "robonix_manifest.yaml"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check(manifest, root, profile_id=None):
    providers = {}
    packages = {}
    for group in ("primitive", "service", "skill"):
        for row in manifest.get(group, []):
            name = row["name"]
            require(name not in providers, f"duplicate provider {name}")
            providers[name] = row

    def package(name):
        require(name in providers, f"provider {name!r} not deployed")
        if name not in packages:
            row = providers[name]
            packages[name] = yaml.safe_load((package_path(row, root) / "package_manifest.yaml").read_text())
        return packages[name]

    def has(name, contract, transport):
        return any(c["name"] == "robonix/" + contract and c.get("transport", "mcp") == transport
                   for c in package(name)["capabilities"])

    def need(name, contract, transport="mcp"):
        require(has(name, contract, transport), f"{name}: missing {contract} ({transport})")

    skills = [r for r in manifest["skill"] if has(r["name"], "skill/pick/pick", "mcp")]
    require(len(skills) == 1, "expected one local pick provider")
    pick = skills[0]["config"]
    services = {
        "service/perception/object_detect": pick["object_detect_for_arm_provider_id"],
        "service/perception/grasp_pose": pick["grasp_planning_provider_id"],
        "service/manipulation": pick["arm_manipulation_provider_id"],
    }
    for dep in package(skills[0]["name"])["depends"]:
        contract = dep["name"].removeprefix("robonix/")
        if contract.startswith("service/"):
            need(services[contract.rsplit("/", 1)[0]], contract)
    vision, planner, motion = [providers[name]["config"] for name in services.values()]
    for cfg in (vision, planner, motion):
        require((root / cfg["workcell_path"]).resolve() == (root / pick["workcell_path"]).resolve(),
                "services and pick must share workcell_path")
    require((root / pick["profiles_path"]).resolve() == (root / planner["profiles_path"]).resolve()
            and pick["default_profile_id"] == planner["default_profile_id"], "planner/pick profiles differ")
    cell = yaml.safe_load((root / pick["workcell_path"]).read_text())
    profiles = yaml.safe_load((root / pick["profiles_path"]).read_text())["profiles"]
    key = profile_id or pick["default_profile_id"]
    require(key in profiles, f"unknown profile {key!r}: {list(profiles)}")
    profile = profiles[key]
    ready = json.loads((root / cell["ready_pose_path"]).read_text())
    places = json.loads((root / cell["place_locations_path"]).read_text())
    allowed = {"auto_place", "default_place_destination", "auto_enable_arm", "arm_enable_timeout_s"}
    require(not ((allowed | {"auto_home", "execution"}) & pick.keys()), "move policy to profile.execution")
    policy = profile.get("execution", {})
    require(isinstance(policy, dict) and not set(policy) - allowed and
            not ((allowed | {"auto_home"}) & profile.keys()), "invalid profile.execution")
    for flag in ("auto_place", "auto_enable_arm"):
        require(type(policy.get(flag, False)) is bool, f"{flag} must be boolean")
    timeout = policy.get("arm_enable_timeout_s", 10)
    require(type(timeout) in (float, int) and .1 <= timeout <= 60, "invalid arm_enable_timeout_s")
    if policy.get("auto_place"):
        target = policy.get("default_place_destination", "")
        require(isinstance(target, str) and target.strip() and
                cell.get("destination_aliases", {}).get(target.strip(), target.strip()) in places,
                f"unknown destination {target}")

    arm = motion["arm_provider_id"]
    backend = cell["motion_backend"]
    require("robot_description_provider_id" not in motion, "use workcell.robot_model instead of a provider")
    require(motion.get("arm_protocol", "standard") == "standard", "this check requires standard arm contracts")
    for method in ("info", "get_state", "stop"):
        need(arm, "primitive/arm/" + method, "grpc")
    named = cell["named_poses"]
    require(isinstance(named, dict), "named_poses must be a mapping")
    observations = profile.get("observation_poses", [profile["observation_pose"]])
    for name in observations + (["home"] if policy.get("auto_place") else []):
        require(not name or name in named, f"unknown named pose {name}")
    require(isinstance(ready, dict), "ready must be a joint target")
    for name, entry in [("ready", ready), *named.items()]:
        if entry == "ready":
            continue
        require(isinstance(entry, dict), f"{name}: expected joint target or ready")
        require("motion_mode" not in entry, f"{name}: remove motion_mode; joint targets are mandatory")
        joints = entry.get("joints_rad")
        require(isinstance(joints, list) and joints and len(joints) == len(ready["joints_rad"])
                and all(type(v) in (int, float) and math.isfinite(v) for v in joints),
                f"{name}: invalid or missing joints_rad")
        names = entry.get("joint_names")
        if names is not None:
            require(isinstance(names, list) and len(names) == len(joints)
                    and all(isinstance(n, str) and n.strip() for n in names)
                    and len(set(names)) == len(names)
                    and (not ready.get("joint_names") or set(names) == set(ready["joint_names"])),
                    f"{name}: invalid joint_names")
    if backend == "native_pose":
        require(cell.get("allow_native_pose") is True, "native_pose not enabled")
        require(profile.get("minimum_motion_check", "endpoint_only") == "endpoint_only",
                "native_pose cannot provide sampled_collision")
        need(arm, "primitive/arm/solve_ik", "grpc")
        actions = ["move_pose", "move_joints"]
    else:
        require(backend == "model_trajectory", f"unknown motion_backend {backend}")
        model = cell.get("robot_model", {})
        require(model.get("collision_model_complete") is True, "incomplete robot_model collision geometry")
        require(model.get("format") in ("mjcf", "urdf") and (root / model.get("path", "")).is_file(),
                "robot_model needs an existing URDF or MJCF file")
        require(model.get("tip_link" if model["format"] == "urdf" else "tool_site"), "missing tool reference")
        actions = ["execute_trajectory"]
    for action in actions:
        for suffix in ("", "/status", "/cancel"):
            need(arm, "primitive/arm/" + action + suffix, "grpc")

    camera = vision["camera_provider_id"]
    protocol = vision.get("camera_protocol", "standard")
    modes = {"standard": ("capture", "mcp"), "snapshot": ("snapshot", "mcp"),
             "snapshot_grpc": ("snapshot", "grpc"), "ros2": ("rgb", "ros2")}
    require(protocol in modes, f"unsupported camera_protocol {protocol}")
    method, transport = modes[protocol]
    need(camera, "primitive/camera/" + method, transport)
    cal_key = profile.get("calibration", "default")
    cal_file = cell.get("calibrations", {}).get(cal_key, cell["calibration_path"] if cal_key == "default" else None)
    require(cal_file, f"unknown calibration {cal_key}")
    cal = json.loads((root / cal_file).read_text())
    frame = cal.get("frame_id", "base" if cal.get("frames") == {"user": 0, "tool": 0} else None)
    require(cal.get("accepted") is True and frame == cell["frame_id"], "calibration not accepted or frame mismatch")
    depth = profile.get("localization", "rgbd" if profile.get("strategy") == "depth_geometry" else "planar") == "rgbd"
    require(not depth or protocol == "standard", "RGB-D requires camera/capture")
    require(depth == (cal.get("format") == "rgbd-extrinsics-v1"), "profile/calibration depth mismatch")
    revision = cal.get("camera_key", cal.get("revision"))
    expected = providers[camera].get("config", {}).get("expected_camera_key")
    require(revision and (not expected or expected == revision), "camera and calibration identity mismatch")
    if protocol != "standard":
        require(vision.get("optical_frame_id") and vision.get("camera_revision") == revision,
                "RGB input requires optical_frame_id and matching camera_revision")
    if vision["backend"] == "yolo":
        require((root / vision["yolo_model_path"]).is_file(), "missing YOLO model")

    tool = pick["end_effector_provider_id"]
    kind = pick.get("end_effector_kind", "gripper")
    settings = profile.get("end_effector", {"kind": "gripper"})
    require(kind == settings["kind"] and kind in ("hand", "gripper"), "profile/tool kind mismatch")
    methods = ["info", "open", "grip"] if kind == "gripper" else ["info", "move_joint"]
    for limit in ("joint_speed_limits", "joint_torque_limits"):
        if kind == "hand" and settings.get(limit):
            methods.append("set_" + limit)
    for method in methods:
        need(tool, f"primitive/{kind}/{method}")
    feedback = {"gripper": {"grpc": "get_state", "ros2": "state"},
                "hand": {"ros2": "state_joint", "mcp": "get_state"}}
    if kind == "hand" and settings.get("holding", {}).get("mode") == "contact":
        require(pick.get("hand_feedback_transport", "mcp") == "mcp", "contact requires hand/get_state")
    transport = pick.get(kind + "_feedback_transport", "grpc" if kind == "gripper" else "mcp")
    require(transport in feedback[kind], f"unknown {kind} feedback transport {transport}")
    need(tool, f"primitive/{kind}/{feedback[kind][transport]}", transport)
    return f"{key}: {arm} ({backend}: {', '.join(actions)}), {camera} ({protocol}), {tool} ({kind}/{transport})"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT)
    parser.add_argument("--profile")
    args = parser.parse_args()
    try:
        print("Offline bindings OK:", check(yaml.safe_load(args.manifest.read_text()),
                                             args.manifest.resolve().parent, args.profile))
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(f"Invalid deployment: {exc}")
