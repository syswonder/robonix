# SPDX-License-Identifier: MulanPSL-2.0
"""Regression coverage for Scene's Atlas channel reconciliation."""

from types import SimpleNamespace
from unittest.mock import patch

from robonix_api.atlas_types import Transport

from scene_service import service
from scene_service.ingest.ros_subscribers import TopicSpec


def test_auto_discovery_does_not_reconnect_known_kinds():
    """Resolve only missing kinds so reconciliation cannot leak channels."""
    contracts = [
        ("rgb", "robonix/primitive/camera/rgb"),
        ("pose", "robonix/service/map/pose"),
    ]
    pose_spec = TopicSpec("pose", "robonix/service/map/pose", "mapping")

    with (
        patch.object(service, "_SCENE_CONTRACTS", contracts),
        patch.object(service, "_DEFAULT_DISABLED_KINDS", frozenset()),
        patch.object(
            service,
            "_resolve_one_contract",
            return_value=pose_spec,
        ) as resolve,
    ):
        specs = service._resolve_auto(
            int(Transport.ROS2),
            known_kinds={"rgb"},
        )

    assert specs == [pose_spec]
    resolve.assert_called_once_with(
        Transport.ROS2,
        "pose",
        "robonix/service/map/pose",
        provider_id="",
    )


def test_explicit_custom_contract_does_not_require_message_type():
    contract_id = "vendor/camera/thermal"
    with patch.object(
        service.ATLAS,
        "find_capability",
        return_value=[SimpleNamespace(provider_id="thermal_camera")],
    ) as find:
        specs = service._build_topic_specs(
            [{"kind": "thermal", "contract": contract_id}], "ros2"
        )

    assert specs == [TopicSpec("thermal", contract_id, "thermal_camera")]
    find.assert_called_once_with(
        contract_id=contract_id, transport=Transport.ROS2, provider_id=""
    )


def test_unpinned_cameras_keep_first_provider_and_explicit_id_is_respected():
    def find(**kwargs):
        return [SimpleNamespace(provider_id=name) for name in ('front','rear')
                if not kwargs['provider_id'] or name==kwargs['provider_id']]
    with patch.object(service.ATLAS,'find_capability',side_effect=find):
        resolve = service._resolve_one_contract
        assert resolve(Transport.ROS2,'rgb','robonix/primitive/camera/rgb').provider_id=='front'
        assert resolve(Transport.ROS2,'rgb','robonix/primitive/camera/rgb',provider_id='rear').provider_id=='rear'
        assert resolve(Transport.ROS2,'rgb','robonix/primitive/camera/rgb',provider_id='missing') is None
