# SPDX-License-Identifier: MulanPSL-2.0
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml


BASE = Path(__file__).resolve().parents[1]
ROOT = BASE.parents[1]
MANIFEST = yaml.safe_load((BASE / "robonix_manifest.yaml").read_text())
SOMA = yaml.safe_load((BASE / MANIFEST["system"]["soma"]["robot_yaml"]).read_text())
MODEL = BASE / SOMA["urdf"]["path"]
ROBOT = ET.parse(MODEL).getroot()
PACKAGES = MANIFEST["primitive"] + MANIFEST["skill"]
SETTINGS = json.loads((BASE / "settings.example.json").read_text())


def parts(node):
    yield node
    for child in node.get("components", []):
        yield from parts(child)


def test_provider_bindings_and_motion_defaults():
    config = {pkg["name"]: pkg["config"] for pkg in PACKAGES}
    assert len(config) == len(PACKAGES) == 4
    arm = config[SETTINGS["arm_provider_id"]]
    gripper = config[SETTINGS["gripper_provider_id"]]
    camera = config[SETTINGS["camera_provider_id"]]
    assert camera["arm_provider_id"] == SETTINGS["arm_provider_id"]
    assert arm["speed_mm_s"] == 50 and arm["move_timeout_s"] == 200
    spec = yaml.safe_load((ROOT / "primitives/arm/dobot_nova/config.spec").read_text())
    assert spec["properties"]["expected_robot_type"]["default"] == 161
    assert "expected_robot_type" not in arm
    assert all("stationarity" not in cfg for cfg in (arm, gripper, camera))
    assert gripper["baudrate"] == 115200 and gripper["slave_id"] == 1
    assert gripper["force_setpoint_percent"] == 20 and gripper["speed_setpoint_percent"] == 1
    assert (gripper["min_opening_width_m"], gripper["max_opening_width_m"]) == (0, .080)
    for device in arm, gripper, camera:
        assert device["calibration_config"] == "${NOVA5_CALIBRATION_CONFIG}"
    for device in arm, gripper:
        assert device["operation_dir"] == "${NOVA5_OPERATION_DIR}"
        assert device["motion_enabled"] is False
        assert device["require_task_owner"] is True
    assert gripper["enable_opening"] is False
    assert gripper["serial_port"] == "${NOVA5_GRIPPER_PORT}"
    assert config["nova5_pick_return"]["settings"] == "${NOVA5_SETTINGS}"
    assert SETTINGS["home_flange_mm_deg"] is None and SETTINGS["allowed_xy_mm"] is None


def test_catalog_covers_both_mesh_licenses():
    asset = yaml.safe_load((BASE / "config/asset_manifest.yaml").read_text())
    assert MANIFEST["catalog"]["license"] == asset["license"] == "MIT AND MulanPSL-2.0"


def test_example_paths_agree():
    lines = (BASE / ".env.example").read_text().splitlines()
    env = dict(line.split("=", 1) for line in lines if "=" in line)
    assert SETTINGS["operation_dir"] == env["NOVA5_OPERATION_DIR"]
    calibration = Path(env["NOVA5_SETTINGS"]).parent / SETTINGS["calibration_config"]
    assert calibration == Path(env["NOVA5_CALIBRATION_CONFIG"])
    assert not env["VLM_API_KEY"]
    assert MANIFEST["system"]["pilot"]["vlm"]["model"] == "${VLM_MODEL}"
    assert env["VLM_MODEL"] == "gpt-6-astra"


def test_calibration_template_matches_deployment():
    from handeye.capture import Stationarity
    from pgi_hand.motion import PGISettings

    example = json.loads((BASE / "config/calibration.example.json").read_text())
    providers = {pkg["name"]: pkg["config"] for pkg in PACKAGES}
    arm = providers[SETTINGS["arm_provider_id"]]
    gripper = providers[SETTINGS["gripper_provider_id"]]
    motion = example["motion"]
    assert not example["robot"]["host"]
    assert example["camera"]["serial"] is None
    assert example["tcp"]["flange_to_tcp_mm_deg"] is None
    assert example["tcp"]["measured_and_verified"] is False
    assert motion["enabled"] is False
    for prefix in ("", "tcp_"):
        for bound in ("min", "max"):
            assert motion[f"{prefix}workspace_{bound}_mm"] is None
    assert motion["speed_mm_s"] == arm["speed_mm_s"]
    assert motion["timeout_s"] == arm["move_timeout_s"]
    assert Stationarity.from_robot(example["robot"]) == Stationarity.from_robot(arm)
    for key, value in vars(PGISettings.from_config(example)).items():
        assert value == gripper[key]


def test_soma_exports_match_local_packages():
    declared = []
    for pkg in PACKAGES:
        folder = (BASE / pkg["path"].replace("${ROBONIX_SOURCE_PATH}", str(ROOT))).resolve()
        assert folder.is_relative_to(ROOT)
        package = yaml.safe_load((folder / "package_manifest.yaml").read_text())
        assert pkg["package_id"] == package["package"]["name"]
        declared.extend((pkg["name"], cap["name"]) for cap in package["capabilities"])
    exports = [(group["provider_id"], cap["path"]) for part in parts(SOMA["robot"])
               for group in part["exports"] for cap in group["capabilities"]]
    assert len(set(declared)) == len(declared)
    assert sorted(exports) == sorted(declared)


def test_arm_chain():
    chain = ["base_link", *(f"Link{i}" for i in range(1, 7)), "flange"]
    for index, (parent, child) in enumerate(zip(chain, chain[1:]), start=1):
        name = "flange_fixed" if child == "flange" else f"joint{index}"
        joint = ROBOT.find(f"joint[@name='{name}']")
        assert joint.find("parent").get("link") == parent
        assert joint.find("child").get("link") == child
    assert len(ROBOT.findall("joint")) == len(ROBOT.findall("link")) - 1


def test_soma_frames_and_joint_limits():
    model = SOMA["urdf"]
    assert ROBOT.get("name") == model["model_name"] == SOMA["robot"]["id"]
    links = [link.get("name") for link in ROBOT.findall("link")]
    assert len(set(links)) == len(links)
    nodes = list(parts(SOMA["robot"]))
    assert {p["urdf_link"] for p in nodes if "urdf_link" in p} <= set(links)
    assert model["root_link"] == "base_link"
    joints = ROBOT.findall("joint[@type='revolute']")
    names = [joint.get("name") for joint in joints]
    assert names == [p["urdf_joint"] for p in nodes if "urdf_joint" in p]
    assert names == [f"joint{i}" for i in range(1, 7)]
    spec = yaml.safe_load((ROOT / "primitives/arm/dobot_nova/config.spec").read_text())
    for bound in ("lower", "upper"):
        values = [float(j.find("limit").get(bound)) for j in joints]
        assert values == spec["properties"][f"joint_{bound}_rad"]["default"]


@pytest.mark.parametrize("child, xyz, rpy", [
    ("white_adapter", [0, 0, .009], [0, 0, 0]),
    ("tcp", [0, 0, .174], [0, 0, 0]),
    ("nova5_wrist_camera_optical", [-.074767591669, .000164257254, .033390556227],
     [.018327530210, -.023340452374, 1.54570129049]),
])
def test_flange_offsets(child, xyz, rpy):
    joint = ROBOT.find(f"./joint[@type='fixed']/child[@link='{child}']/..")
    assert joint.find("parent").get("link") == "flange"
    origin = joint.find("origin")
    for key, expected in (("xyz", xyz), ("rpy", rpy)):
        assert list(map(float, origin.get(key).split())) == pytest.approx(expected)


def test_adapter_collision_geometry():
    plate = ROBOT.find("./link[@name='white_adapter']")
    cap, stem, bar = plate.findall("collision")
    for shape, x in ((cap, 0), (stem, -.0295), (bar, -.071)):
        origin = shape.find("origin")
        assert list(map(float, origin.get("xyz").split())) == pytest.approx([x, 0, -.0045])
        assert list(map(float, origin.get("rpy").split())) == [0, 0, 0]
    cylinder = cap.find("geometry/cylinder")
    assert float(cylinder.get("radius")) == .032
    assert float(cylinder.get("length")) == .009
    for shape, size in ((stem, [.059, .064, .009]), (bar, [.024, .160, .009])):
        actual = shape.find("geometry/box").get("size")
        assert list(map(float, actual.split())) == pytest.approx(size)


def test_tool_and_camera_are_frames_only():
    for name in ("tcp", "nova5_wrist_camera_optical"):
        link = ROBOT.find(f"./link[@name='{name}']")
        assert link.find("visual") is None
        assert link.find("collision") is None


def test_mesh_references():
    paths = {mesh.get("filename") for mesh in ROBOT.iter("mesh")}
    files = json.loads((BASE / "config/assets.json").read_text())["files"]
    assert paths == {"meshes/nova5/base_link.STL", "meshes/white_adapter.stl",
                     *(f"meshes/nova5/Link{i}.STL" for i in range(1, 7))}
    assert set(files) == paths | {"meshes/nova5/LICENSE"}
    for path in paths:
        assert (MODEL.parent / path).resolve().is_relative_to(MODEL.parent / "meshes")


def test_binary_meshes():
    if not (MODEL.parent / "meshes").exists():
        pytest.skip("Install the Nova5 mesh archive to check the binary geometry")
    paths = {(MODEL.parent / mesh.get("filename")).resolve() for mesh in ROBOT.iter("mesh")}
    for path in paths:
        data = path.read_bytes()
        count = int.from_bytes(data[80:84], "little")
        assert count > 0 and len(data) == 84 + count * 50
        triangles = np.frombuffer(data, dtype=[("xyz", "<f4", (4, 3)), ("attr", "<u2")], offset=84)
        assert np.isfinite(triangles["xyz"]).all()
        if path.name == "white_adapter.stl":
            points = triangles["xyz"][:, 1:].reshape(-1, 3)
            np.testing.assert_allclose(points.min(axis=0), [-.083, -.08, -.009], atol=1e-6)
            np.testing.assert_allclose(points.max(axis=0), [.032, .08, 0], atol=1e-6)
            crossbar = points[np.abs(points[:, 1]) > .032001]
            np.testing.assert_allclose(crossbar[:, 0].max(), -.059, atol=1e-6)
