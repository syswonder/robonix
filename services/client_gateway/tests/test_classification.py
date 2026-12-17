import pytest

from client_gateway.classification import classify


@pytest.mark.parametrize("contract_id,mode,message,transport,expected", [
    ("robonix/primitive/quadruped/posture", "rpc", "", "grpc", "unsupported"),
    ("robonix/primitive/gripper/info", "rpc", "", "grpc", "query"),
    ("robonix/primitive/hand/info", "rpc", "", "grpc", "query"),
    ("robonix/primitive/gripper/move", "rpc", "", "grpc", "unsupported"),
    ("robonix/primitive/camera/depth", "topic_out", "sensor_msgs/msg/Image", "ros2", "depth"),
    ("custom/output", "topic_out", "custom/Frame", "grpc", "fields"),
    ("custom/input", "topic_in", "custom/Command", "grpc", "unsupported"),
    ("custom/input", "topic_in", "custom/Command", "ros2", "unsupported"),
    ("robonix/primitive/chassis/twist_in", "topic_in", "geometry_msgs/msg/Twist", "ros2", "twist"),
    ("robonix/primitive/chassis/move", "rpc", "", "grpc", "move"),
    ("robonix/primitive/quadruped/twist_in", "topic_in", "geometry_msgs/msg/Twist", "ros2", "twist"),
    ("robonix/primitive/quadruped/move", "rpc", "", "grpc", "move"),
    ("robonix/primitive/camera/depth_snapshot", "rpc", "", "mcp", "query"),
])
def test_classifies_capability(contract_id, mode, message, transport, expected):
    _, kind, reason = classify(contract_id, mode, message, transport)
    assert kind == expected
    assert bool(reason) == (expected == "unsupported")


def test_custom_rpc_and_stream_require_explicit_read_only_configuration():
    for mode in ("rpc", "rpc_server_stream"):
        contract = "custom/get_and_reset"
        assert classify(contract, mode, "", "grpc")[1] == "unsupported"
        expected = "query" if mode == "rpc" else "stream"
        assert classify(contract, mode, "", "grpc", {contract})[1] == expected
    assert classify("custom/lookup", "rpc", "", "grpc", {"custom/lookup"})[1] == "query"
