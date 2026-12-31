# SPDX-License-Identifier: MulanPSL-2.0
from unittest.mock import Mock

import atlas_pb2
import pytest

from nova5_wrist import feedback
from wrist_rgb.feedback import arm_feedback


@pytest.mark.parametrize("endpoint", ["localhost:7", "127.0.0.1:0", "127.0.0.1:65536",
                                      "192.0.2.1:50051", "127.0.0.1:1,192.0.2.1:2"])
def test_refuse_nonlocal_or_invalid_endpoint(endpoint, monkeypatch):
    dial = Mock(side_effect=AssertionError)
    monkeypatch.setattr(feedback.grpc, "insecure_channel", dial)
    monkeypatch.setenv("ROBONIX_ATLAS", endpoint)
    with pytest.raises(ValueError, match="same-host"), arm_feedback("arm"):
        pytest.fail("unexpected binding")
    dial.assert_not_called()


def test_release_remote_binding_without_dialing_it(monkeypatch):
    atlas = Mock()
    atlas.ConnectCapability.return_value = atlas_pb2.ConnectCapabilityResponse(
        endpoint="192.0.2.1:8000", channel_id="channel"
    )
    monkeypatch.setenv("ROBONIX_ATLAS", "127.0.0.1:50051")
    monkeypatch.setattr(feedback.atlas_pb2_grpc, "AtlasStub", lambda channel: atlas)
    with pytest.raises(ValueError, match="same-host"), arm_feedback("arm"):
        pytest.fail("unexpected binding")
    atlas.DisconnectCapability.assert_called_once_with(
        atlas_pb2.DisconnectCapabilityRequest(channel_id="channel"), timeout=1
    )
