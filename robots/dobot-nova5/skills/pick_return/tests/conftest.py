# SPDX-License-Identifier: MulanPSL-2.0
import pytest
from handeye.geometry import pose_to_transform
from handeye.workflow import digest, save_json


@pytest.fixture
def installation(tmp_path, request):
    board = dict(inner_corners=[9, 6], square_size_mm=25, top_left_black=True, print_size_verified=True)
    camera = dict(backend="orbbec", serial="test", width=640, height=480, fps=15, format="BGR")
    config = dict(
        board=board, camera=camera,
        robot=dict(pose_stability=getattr(request, "param", False)),
        tcp=dict(flange_to_tcp_mm_deg=[0, 0, 174, 0, 0, 0], measured_and_verified=True),
        validation=dict(intrinsics_max_rms_px=1, board_max_rms_px=1,
                        handeye_translation_rms_mm=3, handeye_rotation_rms_deg=1),
        files=dict(intrinsics="k.json", handeye="hand.json", plane="plane.json"),
        motion=dict(enabled=True, speed_mm_s=50, workspace_min_mm=[220, -90, -90],
                    workspace_max_mm=[630, 0, 620]),
    )
    save_json(tmp_path / "config.json", config)
    save_json(tmp_path / "k.json", dict(
        board=board, camera_identity=dict(camera, name="Orbbec Gemini 336L"),
        image_size=[640, 480], rms=.15, dist=[0]*5, K=[[600, 0, 320], [0, 600, 240], [0, 0, 1]],
    ))
    save_json(tmp_path / "hand.json", dict(
        quality_passed=True, intrinsics_sha256=digest(tmp_path / "k.json"),
        T_flange_camera=pose_to_transform([10, 0, 174, 0, 0, 0]).tolist(),
        metrics=dict(board_position_rms_mm=.2, board_rotation_rms_deg=.1),
        views=[dict(reprojection_rms_px=.2)],
    ))
    save_json(tmp_path / "plane.json", dict(
        handeye_sha256=digest(tmp_path / "hand.json"), normal=[0, 0, 1],
        offset_mm=0, quality=dict(reprojection_rms_px=.2),
    ))
    folder = tmp_path / "operations"
    folder.mkdir(mode=0o700)
    path = tmp_path / "settings.json"
    save_json(path, dict(
        operation_dir=str(folder), calibration_config="config.json",
        object_description="box", object_height_mm=50, allowed_xy_mm=[[450, 550], [-80, -5]],
        home_flange_mm_deg=[510, -30, 424, 180, 0, 180],
    ))
    return path
