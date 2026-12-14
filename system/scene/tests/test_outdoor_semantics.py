# SPDX-License-Identifier: MulanPSL-2.0

import asyncio
import json
from types import SimpleNamespace

import pytest

from scene_service import mcp_tools
from scene_service.outdoor import OutdoorScene


def scene_case():
    origin = {"latitude": 30., "longitude": 120.}
    snapshot = dict(ok=True, map_id="outdoor-map", version="a" * 16, origin_wgs84=origin,
                    network={"roads": [{"id": "r1", "name": "Riverside Trail",
                                        "points": [{"x": 0., "y": 0.}, {"x": 50., "y": 0.}]}]})
    annotations = [
        {"name": "Fountain", "annotation_id": "p1", "kind": "poi", "points": [[7., 0.]]},
        {"name": "Garden", "annotation_id": "a1", "kind": "region",
         "points": [[30., -2.], [40., -2.], [40., 2.], [30., 2.]]},
        {"name": "Old Gazebo", "annotation_id": "p2", "kind": "poi", "points": [[12., 0.]], "stale": True},
    ]
    case = SimpleNamespace(snapshot=snapshot, plans=[], recording=False)

    def mapping(op, request=None):
        if op == "status":
            return {**snapshot, "session": {"state": "recording" if case.recording else "finished"}}
        if op == "get_map":
            return snapshot
        assert op == "plan_route"
        case.plans.append(request)
        return {**request, "ok": True, "frame_id": "map", "origin_wgs84": origin,
                "reference_path": [request["start"], request["goal"]]}

    def reference_request(route, request_id):
        return {"frame_id": "map", "map_id": route["map_id"], "version": route["version"],
                "origin_wgs84": origin, "goal": route["goal"],
                "reference_path": route["reference_path"], "request_id": request_id}

    nav = SimpleNamespace(execution_enabled=True, reference_request=reference_request,
                          status=lambda: dict(ready=True, coordinate_reference_matches_map=True,
                                              pose={"x": 2., "y": 0., "age_s": .1}))
    scene = OutdoorScene(SimpleNamespace(outdoor=mapping, check_identity=lambda *_: None),
                         {"map_type": "outdoor", "map_id": snapshot["map_id"], "version": snapshot["version"]},
                         SimpleNamespace(list_json=lambda: annotations, map_id=snapshot["map_id"]),
                         None, None, asyncio.Lock(), {"reason": None}, nav)
    return scene, case


def test_scene_native_tools_expose_region_point_and_named_road_and_prepare_route():
    async def verify():
        scene, case = scene_case()
        mcp_tools.attach_outdoor_scene(scene)
        try:
            catalog = await mcp_tools.list_outdoor_targets(mcp_tools.ListOutdoorTargets_Request())
            assert catalog.ok and catalog.robot_pose_known and catalog.robot_x == 2.
            assert {(t.name, t.kind, t.enabled) for t in catalog.targets} == {
                ("Fountain", "poi", True), ("Garden", "region", True),
                ("Old Gazebo", "poi", False), ("Riverside Trail", "road", True),
            }
            resolve = mcp_tools.ResolveOutdoorTarget_Request(map_id=catalog.map_id,
                              map_version=catalog.map_version, target_id="annotation:a1")
            response = await asyncio.to_thread(
                lambda: asyncio.run(mcp_tools.resolve_outdoor_target(resolve))
            )
            assert response.ok
            ready = json.loads(response.execution_json)
            assert ready["goal"] == {"x": 35., "y": 0.}
            assert len(ready["request_id"]) == 32
            assert len(case.plans) == 1
            assert case.plans[0]["start"] == {"x": 2., "y": 0.}
        finally:
            mcp_tools.attach_outdoor_scene(None)

    asyncio.run(verify())


@pytest.mark.parametrize(("kind", "error"), [
    ("wrong-version", "map has changed"),
    ("stale", "current, enabled"),
    ("recording", "Finish outdoor recording"),
])
def test_scene_declines_invalid_target_without_submitting_to_navigation(kind, error):
    async def verify():
        scene, case = scene_case()
        if kind == "recording":
            case.recording = True
        version = "old" if kind == "wrong-version" else case.snapshot["version"]
        target = "annotation:p2" if kind == "stale" else "annotation:p1"
        with pytest.raises(ValueError, match=error):
            await scene.resolve_outdoor_target(case.snapshot["map_id"], version, target)
        assert not case.plans

    asyncio.run(verify())
