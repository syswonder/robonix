from dataclasses import replace
import struct

import httpx
import json
import time
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from google.protobuf.wrappers_pb2 import StringValue

from client_gateway.capabilities import Capabilities, CommandError, _jsonable, instance_id, validate_render_message
from client_gateway.app import create_app
from client_gateway.config import GatewayConfig
from robonix_api.atlas_types import Capability, CapabilityProvider, ContractDescriptor, Kind, LifecycleState, Transport
from test_capabilities import FakeAtlas, FakeChannel, provider


@pytest.mark.parametrize("fmt", ["rgb8; jpeg compressed bgr8", "jpeg", "jpg"])
def test_compressed_jpeg_preserves_ros_camera_frames(fmt):
    from client_gateway.rendering import compressed_image
    assert compressed_image(SimpleNamespace(format=fmt, data=b"jpeg frame")) == b"jpeg frame"


def test_compressed_png_ros_format_is_converted_to_jpeg():
    import io
    from PIL import Image
    from client_gateway.rendering import compressed_image
    image = io.BytesIO()
    Image.new("RGB", (2, 2), (1, 2, 3)).save(image, format="PNG")
    encoded = compressed_image(SimpleNamespace(format="rgb8; png compressed rgb8", data=image.getvalue()))
    assert Image.open(io.BytesIO(encoded)).format == "JPEG"


def test_failed_channel_closes_stop_new_queries_until_retry_succeeds():
    atlas = FakeAtlas()
    contract = "test/read"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="rpc")]
    atlas.providers = [provider("sensor", contract)]
    recover = Event()
    channels = []

    class Channel(FakeChannel):
        def call(self, request, *, timeout):
            return {"ok": True}

        def close(self, *, timeout):
            if not recover.is_set():
                raise TimeoutError("Atlas disconnect failed")
            super().close(timeout=timeout)

    def connect(**kwargs):
        channel = Channel()
        channels.append(channel)
        return channel

    atlas.connect_channel = connect
    caps = Capabilities(atlas, "test", GatewayConfig(read_only_contracts={contract}))
    with patch("client_gateway.capabilities.MAX_CHANNELS", 3):
        caps.refresh()
        ident = instance_id("sensor", contract)
        for _ in range(3):
            assert caps.invoke(ident, {}) == {"ok": True}
        for _ in range(10):
            with pytest.raises(CommandError) as error:
                caps.invoke(ident, {})
            assert error.value.status == 503
        assert len(channels) == len(caps.retired) == 3
        recover.set()
        caps.refresh()
        assert not caps.retired
        assert all(channel.closed for channel in channels)
        assert caps.invoke(ident, {}) == {"ok": True}
    caps.close()


def test_retry_keeps_slot_reserved_without_holding_connect_lock():
    atlas = FakeAtlas()
    entered, release = Event(), Event()

    class Channel(FakeChannel):
        attempts = 0

        def close(self, *, timeout):
            self.attempts += 1
            if self.attempts == 1:
                raise TimeoutError("retry")
            entered.set()
            assert release.wait(3)
            super().close(timeout=timeout)

    atlas.connect_channel = lambda **kwargs: Channel()
    caps = Capabilities(atlas, "test", GatewayConfig())
    binding = SimpleNamespace(provider_id="sensor", contract_id="test/read", transport=Transport.GRPC)
    with patch("client_gateway.capabilities.MAX_CHANNELS", 1):
        channel = caps._connect_channel(binding)
        caps.close_channel(channel)
        worker = Thread(target=caps.refresh)
        worker.start()
        try:
            assert entered.wait(1)
            assert caps.connect_lock.acquire(timeout=0.2)
            caps.connect_lock.release()
            with pytest.raises(CommandError) as error:
                caps._connect_channel(binding)
            assert error.value.status == 503
        finally:
            release.set()
            worker.join(3)
        assert not worker.is_alive()
        assert channel.closed and not caps.retired
        replacement = caps._connect_channel(binding)
        replacement.attempts = 1
        caps.close_channel(replacement)


def test_failed_setup_with_failed_cleanup_retains_capacity_and_retries_on_discovery_failure():
    atlas = FakeAtlas()
    channels = []
    recovered = Event()

    class Channel(FakeChannel):
        def close(self, *, timeout):
            if not recovered.is_set():
                raise TimeoutError("Atlas disconnect failed")
            super().close(timeout=timeout)

    def connect(**kwargs):
        channel = Channel()
        channels.append(channel)
        error = RuntimeError("setup and cleanup failed")
        error.channel = channel
        raise error

    atlas.connect_channel = connect
    caps = Capabilities(atlas, "test", GatewayConfig())
    binding = SimpleNamespace(provider_id="sensor", contract_id="test/read", transport=Transport.GRPC)
    with patch("client_gateway.capabilities.MAX_CHANNELS", 2):
        for _ in range(2):
            with pytest.raises(RuntimeError, match="setup and cleanup"):
                caps._connect_channel(binding)
        with pytest.raises(CommandError) as error:
            caps._connect_channel(binding)
        assert error.value.status == 503
        assert len(caps.retired) == len(channels) == 2
        atlas.failed = True
        recovered.set()
        caps.refresh()
        assert all(channel.closed for channel in channels)
        assert not caps.retired


def test_channel_limit_reserves_slots_during_concurrent_connects():
    from concurrent.futures import ThreadPoolExecutor
    from threading import Lock

    atlas = FakeAtlas()
    entered, release = Event(), Event()
    lock, count = Lock(), [0]

    def connect(**kwargs):
        with lock:
            count[0] += 1
            if count[0] == 2:
                entered.set()
        assert release.wait(3)
        return FakeChannel()

    atlas.connect_channel = connect
    caps = Capabilities(atlas, "test", GatewayConfig())
    binding = SimpleNamespace(provider_id="sensor", contract_id="test/read", transport=Transport.GRPC)
    with patch("client_gateway.capabilities.MAX_CHANNELS", 2), ThreadPoolExecutor(max_workers=2) as pool:
        futures = [pool.submit(caps._connect_channel, binding) for _ in range(2)]
        try:
            assert entered.wait(1)
            with pytest.raises(CommandError) as error:
                caps._connect_channel(binding)
            assert error.value.status == 503
        finally:
            release.set()
        channels = [future.result(timeout=3) for future in futures]
        assert count[0] == 2
        for channel in channels:
            caps.close_channel(channel)
        caps.close_channel(caps._connect_channel(binding))


def test_idle_release_discards_inflight_decode_and_source_reopens():
    atlas = FakeAtlas()
    contract = "robonix/primitive/camera/depth"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/Image")]
    atlas.providers = [provider("camera", contract)]
    caps = Capabilities(atlas, "test", GatewayConfig(source_idle_ttl_s=.1))
    try:
        caps.refresh()
        entry = caps.activate(instance_id("camera", contract))
        started, finish = Event(), Event()
        def validate(message, kind):
            started.set()
            assert finish.wait(2)
            return validate_render_message(message, kind)
        message = SimpleNamespace(width=1, height=1, encoding="32FC1", step=4,
                                  is_bigendian=False, data=b"\0" * 4)
        with patch("client_gateway.capabilities.validate_render_message", side_effect=validate):
            worker = Thread(target=entry.channel.callback, args=(message,))
            worker.start()
            assert started.wait(1)
            entry.last_access = time.monotonic() - 1
            caps.expire_idle()
            finish.set()
            worker.join(2)
        assert not worker.is_alive()
        assert entry.view.sample is None
        assert entry.raw_sample is None
        assert entry.status(True) == "idle"
        caps.activate(entry.id)
        entry.channel.callback(message)
        assert entry.status(True) == "ready"
    finally:
        caps.close()


@pytest.mark.parametrize("ack", [{"error": "ROS2 not initialized"}, {"status": "failed"}, None, "invalid JSON"])
def test_unconfirmed_move_closes_channel_but_keeps_ownership(ack):
    atlas = FakeAtlas()
    contract = "robonix/primitive/chassis/move"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="rpc")]
    atlas.providers = [CapabilityProvider("base", Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE,
        registration_id="test", capabilities=(Capability("base", Kind.PRIMITIVE, contract, Transport.GRPC),))]
    channel = FakeChannel()
    channel.call = lambda *args, **kwargs: SimpleNamespace(status=SimpleNamespace(
        data=json.dumps(ack) if not isinstance(ack, str) else ack))
    atlas.connect_channel = lambda **kwargs: channel
    caps = Capabilities(atlas, "test", GatewayConfig(move_limits={"base": {"forward_m": .1, "rotate_deg": 15}}))
    try:
        caps.refresh()
        with pytest.raises(CommandError) as error:
            caps.move(instance_id("base", contract), .1, 0, owner="test")
        assert error.value.status == 503
        assert channel.closed
        assert caps.catalog()["controllers"][0]["status"] == "unavailable"
        with pytest.raises(CommandError) as blocked:
            caps.move(instance_id("base", contract), .1, 0, owner="test")
        assert blocked.value.status == 409
    finally:
        caps.close()


def test_protobuf_preview_uses_the_same_string_bound():
    assert _jsonable(StringValue(value="x" * 10000)) == "x" * 256


def test_default_pointcloud_rejects_layout_before_copying_payload():
    atlas = FakeAtlas()
    contract = "test/pointcloud"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/PointCloud2")]
    atlas.providers = [provider("lidar", contract)]
    caps = Capabilities(atlas, "test", GatewayConfig())
    try:
        caps.refresh()
        entry = caps.activate(instance_id("lidar", contract))
        entry.channel.callback(SimpleNamespace(width=1000000, height=1, point_step=12,
            row_step=12000000, data=b"\0" * 12, fields=[]))
        assert entry.view.sample is None
        assert entry.raw_sample is None
        assert entry.status(True) == "unavailable"
    finally:
        caps.close()


def test_depth_only_encodes_a_requested_preview_and_reuses_the_sample():
    import client_gateway.rendering as module
    atlas = FakeAtlas()
    contract = "robonix/primitive/camera/depth"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/Image")]
    atlas.providers = [provider("camera", contract)]
    caps = Capabilities(atlas, "test", GatewayConfig())
    try:
        caps.refresh()
        entry = caps.activate(instance_id("camera", contract))
        message = SimpleNamespace(width=2, height=1, encoding="16UC1", step=4,
            is_bigendian=False, data=struct.pack("<2H", 100, 200))
        with patch.object(module, "depth_image", wraps=module.depth_image) as encode:
            entry.channel.callback(message)
            assert encode.call_count == 0
            raw = entry.view.depth_sample(entry.view.sample)
            assert raw.payload[1] == message.data
            assert raw.layout["unit"] == "m"
            assert encode.call_count == 0
            first = entry.view.depth_sample(entry.view.sample, preview=True)
            second = entry.view.depth_sample(entry.view.sample, preview=True)
            assert first.payload is second.payload
            assert first.payload[0].startswith(b"\xff\xd8")
            assert first.layout["min"] == .1
            assert first.layout["max"] == .2
            assert encode.call_count == 1
    finally:
        caps.close()


def test_binary_conditions_cover_variant_recreation_and_unchanged_samples():
    import asyncio
    asyncio.run(binary_conditions())


async def binary_conditions():
    atlas = FakeAtlas()
    contract = "test/scan"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/LaserScan")]
    atlas.providers = [provider("lidar", contract)]
    caps = Capabilities(atlas, "test", GatewayConfig())
    message = SimpleNamespace(ranges=[1., 2.], intensities=[], angle_min=0., angle_max=1.,
        angle_increment=.5, range_min=.1, range_max=10.)
    try:
        caps.refresh()
        ident = instance_id("lidar", contract)
        entry = caps.activate(ident)
        entry.channel.callback(message)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(caps.config, caps)),
                                     base_url="http://gateway") as client:
            path = f"/api/v1/sources/{ident}/binary"
            first = await client.get(path)
            assert first.content == struct.pack("<2f", 1, 2)
            etag = first.headers["etag"]
            second = await client.get(path, headers={"if-none-match": etag})
            assert second.status_code == 304
            assert second.content == b""
            changed_view = await client.get(path, params={"kind": "scan2d", "mapping": '{"ranges":"ranges"}'},
                                             headers={"if-none-match": etag})
            assert changed_view.status_code == 200
            assert changed_view.headers["etag"] != etag
            atlas.providers = [replace(atlas.providers[0], registration_id="replacement")]
            caps.refresh()
            entry = caps.activate(ident)
            entry.channel.callback(message)
            replaced = await client.get(path, headers={"if-none-match": etag})
            assert replaced.status_code == 200
            assert replaced.headers["etag"] != etag
            entry.view.sample = entry.view.sample._replace(received_at=time.monotonic() - 10)
            unchanged = await client.get(path, headers={"if-none-match": replaced.headers["etag"]})
            assert unchanged.status_code == 304
    finally:
        caps.close()


def test_joint_limits_cache_tracks_provider_registration_and_closes_soma_channels():
    atlas = FakeAtlas()
    yaml = "robonix/system/soma/get_yaml"
    urdf = "robonix/system/soma/get_urdf"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="rpc") for contract in (yaml, urdf)]
    atlas.providers = [provider("soma", yaml, urdf)]
    calls = []
    def connect(**kwargs):
        channel = FakeChannel()
        contract = kwargs["contract_id"]
        channel.call = lambda request, **kw: SimpleNamespace(robot_id="robot") if contract == yaml else SimpleNamespace(
            urdf_xml='<robot><joint name="a" type="revolute"><limit lower="-2" upper="2"/></joint>'
                     '<joint name="bad" type="revolute"><limit lower="nan" upper="inf"/></joint>'
                     '<joint name="slide" type="prismatic"><limit lower="0" upper="0.2"/></joint>'
                     '<joint name="spin" type="continuous"/>'
                     '<joint name="fixed" type="fixed"><limit lower="0" upper="1"/></joint></robot>')
        calls.append(channel)
        return channel
    atlas.connect_channel = connect
    caps = Capabilities(atlas, "test", GatewayConfig())
    try:
        caps.refresh()
        assert caps.joint_limits() == {"limits": {"a": [-2, 2], "slide": [0, 0.2]}}
        assert caps.joint_limits() == {"limits": {"a": [-2, 2], "slide": [0, 0.2]}}
        assert len(calls) == 2 and all(channel.closed for channel in calls)
        atlas.providers = [replace(atlas.providers[0], registration_id="replacement")]
        caps.refresh()
        caps.joint_limits()
        assert len(calls) == 4 and all(channel.closed for channel in calls)
    finally:
        caps.close()


def controlled_base():
    from client_gateway.capabilities import TWIST
    atlas = FakeAtlas()
    atlas.providers = [provider('base', TWIST)]
    caps = Capabilities(atlas, 'test', GatewayConfig(
        controllers={'base': {'linear_x_max_mps': .25, 'linear_y_max_mps': 0, 'angular_z_max_rad_s': .5}},
        move_limits={'base': {'forward_m': .1, 'rotate_deg': 15}}))
    caps.refresh()
    return atlas, caps, instance_id('base', TWIST)


def test_control_owner_timeout_late_stop_and_discovery_failure():
    atlas, caps, ident = controlled_base()
    try:
        with pytest.raises(CommandError) as missing:
            caps.publish(ident, .1, 0)
        assert missing.value.status == 422
        caps.publish(ident, .1, 0, owner='one')
        channel = caps.instances[ident].channel
        with pytest.raises(CommandError) as conflict:
            caps.publish(ident, .1, 0, owner='two')
        assert conflict.value.status == 409
        deadline = caps.controls.active['base'].deadline
        with patch('client_gateway.capabilities.time.monotonic', return_value=deadline+.01):
            caps.expire_controls()
        assert channel.commands[-1] == {'linear': {'x': 0., 'y': 0.}, 'angular': {'z': 0.}}
        caps.publish(ident, .05, 0, owner='two')
        with pytest.raises(CommandError):
            caps.publish(ident, 0, 0, owner='one')
        assert channel.commands[-1]['linear']['x'] == .05
        caps.discovery_ok = False
        caps.expire_controls()
        assert channel.commands[-1]['linear']['x'] == 0
        assert 'base' not in caps.controls.active
    finally:
        caps.close()


def test_unconfirmed_watchdog_stop_retains_owner_until_zero_is_delivered():
    _, caps, ident = controlled_base()
    try:
        caps.publish(ident, .1, 0, owner='one')
        entry = caps.instances[ident]
        caps.controls.active['base'].deadline = 0
        with patch.object(entry.channel, 'publish', side_effect=RuntimeError('ROS unavailable')):
            caps.expire_controls()
        assert caps.controls.active['base'].owner == 'one'
        with pytest.raises(CommandError) as conflict:
            caps.publish(ident, .1, 0, owner='two')
        assert conflict.value.status == 409
        caps.expire_controls()
        assert 'base' not in caps.controls.active
    finally:
        caps.close()


def test_provider_replacement_stops_old_continuous_command():
    from client_gateway.capabilities import TWIST
    atlas, caps, ident = controlled_base()
    try:
        caps.publish(ident, .1, 0, owner='one')
        old = caps.instances[ident].channel
        atlas.providers = [replace(atlas.providers[0], registration_id='replacement')]
        caps.refresh()
        assert old.commands[-1]['linear']['x'] == 0
        assert old.closed
        caps.publish(ident, .05, 0, owner='two')
    finally:
        caps.close()


def test_watchdog_runs_while_discovery_is_blocked():
    import asyncio
    async def check():
        _, caps, ident = controlled_base()
        caps.config.command_timeout_s = .2
        caps.publish(ident, .1, 0, owner='one')
        channel = caps.instances[ident].channel
        entered, resume = Event(), Event()
        stop = asyncio.Event()
        def blocked_refresh():
            entered.set()
            assert resume.wait(2)
        caps.refresh = blocked_refresh
        runner = asyncio.create_task(caps.run(stop))
        try:
            async def stopped():
                while not entered.is_set() or channel.commands[-1]['linear']['x']:
                    await asyncio.sleep(.01)
            await asyncio.wait_for(stopped(), 1)
        finally:
            stop.set()
            resume.set()
            await runner
    asyncio.run(check())


def test_move_and_twist_share_provider_ownership_and_unknown_move_is_not_retried():
    from client_gateway.capabilities import TWIST
    atlas, caps, twist = controlled_base()
    contract = 'robonix/primitive/chassis/move'
    atlas.extra_contracts = [ContractDescriptor(contract, '1', mode='rpc')]
    base = atlas.providers[0]
    atlas.providers = [replace(base, capabilities=base.capabilities + (
        Capability('base', Kind.PRIMITIVE, contract, Transport.GRPC),))]
    caps.refresh()
    move = instance_id('base', contract)
    original = atlas.connect_channel
    started, finish = Event(), Event()
    def connect(**kwargs):
        channel = original(**kwargs)
        if kwargs['contract_id'] == contract:
            def call(*args, **kwargs):
                started.set()
                assert finish.wait(2)
                raise TimeoutError('outcome unknown')
            channel.call = call
        return channel
    atlas.connect_channel = connect
    errors = []
    request_id = f"{time.time_ns() // 1_000_000}-{'b' * 32}"
    def moving():
        try: caps.move(move, .05, 0, owner='step', request_id=request_id)
        except CommandError as error: errors.append(error)
    try:
        caps.publish(twist, .1, 0, owner='drive')
        with pytest.raises(CommandError) as busy:
            caps.move(move, .05, 0, owner='step')
        assert busy.value.status == 409
        caps.publish(twist, 0, 0, owner='drive')
        thread = Thread(target=moving)
        thread.start()
        assert started.wait(1)
        with pytest.raises(CommandError, match="still executing"):
            caps.move(move, .05, 0, owner='step', request_id=request_id)
        with pytest.raises(CommandError, match="different parameters"):
            caps.move(move, .06, 0, owner='step', request_id=request_id)
        with pytest.raises(CommandError):
            caps.publish(twist, .1, 0, owner='drive')
        finish.set()
        thread.join(2)
        assert errors and errors[0].status == 503
        with pytest.raises(CommandError, match="unconfirmed"):
            caps.move(move, .05, 0, owner='step', request_id=request_id)
        with pytest.raises(CommandError) as unknown:
            caps.move(move, .05, 0, owner='step')
        assert unknown.value.status == 409
        with pytest.raises(CommandError):
            caps.publish(twist, 0, 0, owner='drive')
        atlas.failed = True
        caps.refresh()
        atlas.failed = False
        caps.refresh()
        with pytest.raises(CommandError):
            caps.move(move, .05, 0, owner='step')
        atlas.providers = []
        caps.refresh()
        atlas.providers = [replace(base, capabilities=base.capabilities + (
            Capability('base', Kind.PRIMITIVE, contract, Transport.GRPC),))]
        caps.refresh()
        with pytest.raises(CommandError):
            caps.move(move, .05, 0, owner='step')
        assert len(atlas.channels['base', contract]) == 1
        atlas.providers = [replace(base, registration_id='replacement')]
        caps.refresh()
        caps.publish(twist, .03, 0, owner='new-driver')
        caps.publish(twist, 0, 0, owner='new-driver')
    finally:
        finish.set()
        caps.close()


def test_sample_diagnostics_distinguish_waiting_stale_and_decoding_recovery():
    from client_gateway.capabilities import RGB
    from test_capabilities import image
    atlas = FakeAtlas()
    atlas.providers = [provider('camera', RGB)]
    caps = Capabilities(atlas, 'test', GatewayConfig())
    try:
        caps.refresh()
        entry = caps.activate(instance_id('camera', RGB))
        waiting = entry.public(True)
        assert waiting['status'] == 'waiting' and waiting['sample_age_s'] is None
        entry.channel.callback(SimpleNamespace(width=0, height=0, encoding='rgb8',step=0,data=b''))
        assert entry.public(True)['decode_error']
        with patch('client_gateway.capabilities.time.monotonic', return_value=time.monotonic()+.2):
            entry.channel.callback(image([255,0,0]))
        assert 'decode_error' not in entry.public(True)
        entry.view.sample = entry.view.sample._replace(received_at=time.monotonic()-4)
        entry.raw_sample = entry.view.sample
        aged = entry.public(True)
        assert aged['status'] == 'ready' and aged['sample_age_s'] >= 4
    finally:
        caps.close()


def test_concurrent_requests_wait_for_the_same_first_sample():
    import asyncio

    async def check():
        from test_capabilities import RGB, image
        atlas = FakeAtlas()
        atlas.providers = [provider("camera", RGB)]
        caps = Capabilities(atlas, "test", GatewayConfig())
        caps.refresh()
        ident = instance_id("camera", RGB)
        try:
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(caps.config, caps)),
                                         base_url="http://gateway") as client:
                path = f"/api/v1/sources/{ident}/snapshot"
                first = asyncio.create_task(client.get(path))
                for _ in range(100):
                    entry = caps.source(ident)
                    if entry.channel is not None and hasattr(entry.channel, "callback"):
                        break
                    await asyncio.sleep(.01)
                else:
                    raise AssertionError("Source did not open")
                second = asyncio.create_task(client.get(path))
                await asyncio.sleep(.1)
                assert not second.done(), "Concurrent consumer returned before the first sample"
                entry.channel.callback(image((10, 20, 30)))
                responses = await asyncio.gather(first, second)
                assert all(r.status_code == 200 and r.content.startswith(b"\xff\xd8") for r in responses)
                assert len(atlas.channels[("camera", RGB)]) == 1
        finally:
            caps.close()

    asyncio.run(check())

def test_unconfirmed_stop_survives_rediscovery_of_same_registration():
    atlas, caps, ident = controlled_base()
    try:
        caps.publish(ident, .1, 0, owner="first")
        old = caps.instances[ident].channel
        atlas.failed = True
        caps.refresh()
        with patch.object(old, "publish", side_effect=OSError("unavailable")):
            caps.expire_controls()
            atlas.failed = False
            caps.refresh()

        new = caps.instances[ident].channel
        assert old.closed and new is not old
        assert caps.catalog()["controllers"][0]["control_busy"]
        for owner in ("first", "second"):
            with pytest.raises(CommandError) as conflict:
                caps.publish(ident, .1, 0, owner=owner)
            assert conflict.value.status == 409
        assert not new.commands
        caps.expire_controls()
        assert new.commands == [{"linear": {"x": 0.0, "y": 0.0}, "angular": {"z": 0.0}}]
        caps.publish(ident, .1, 0, owner="second")
    finally:
        caps.close()

def test_late_mapped_render_does_not_repopulate_an_idle_source():
    from client_gateway import capabilities
    from test_capabilities import RGB, image

    atlas = FakeAtlas()
    atlas.providers = [provider("camera", RGB)]
    caps = Capabilities(atlas, "test", GatewayConfig())
    caps.refresh()
    try:
        entry = caps.activate(instance_id("camera", RGB))
        entry.channel.callback(image((1, 2, 3)))
        render = capabilities.mapped_view

        def expire_during_render(*args):
            entry.last_access = time.monotonic() - caps.config.source_idle_ttl_s - 1
            caps.expire_idle()
            return render(*args)

        with patch.object(capabilities, "mapped_view", side_effect=expire_during_render):
            entry.rendered("rgb")
        assert entry.status(True) == "idle"
        assert entry.raw_sample is None and not entry.render_cache
    finally:
        caps.close()


def test_control_request_for_replaced_registration_is_rejected():
    from client_gateway.capabilities import TWIST
    atlas, caps, ident = controlled_base()
    try:
        caps.publish(ident, .1, 0, owner="held", registration="first")
        atlas.providers = [replace(atlas.providers[0], registration_id="new")]
        caps.refresh()
        with pytest.raises(CommandError) as rejected:
            caps.publish(ident, .1, 0, owner="held", registration="first")
        assert rejected.value.status == 409
        # Stale registration must not open a channel on the replacement provider.
        assert len(atlas.channels["base", TWIST]) == 1
    finally:
        caps.close()


def test_stale_bounded_move_never_opens_provider_channel():
    atlas = FakeAtlas()
    contract = "robonix/primitive/chassis/move"
    atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="rpc")]
    atlas.providers = [CapabilityProvider("base", Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE,
        registration_id="new", capabilities=(Capability("base", Kind.PRIMITIVE, contract, Transport.GRPC),))]
    caps = Capabilities(atlas, "test", GatewayConfig())
    try:
        caps.refresh()
        with pytest.raises(CommandError) as error:
            caps.move(instance_id("base", contract), .1, 0, owner="held", registration="old")
        assert error.value.status == 409
        assert not atlas.channels
    finally:
        caps.close()


def test_publish_and_active_source_do_not_block_on_connect_lock():
    from client_gateway.capabilities import RGB, TWIST

    atlas = FakeAtlas()
    atlas.providers = [provider("base", TWIST), provider("slow_cam", RGB)]
    caps = Capabilities(atlas, "test", GatewayConfig(
        controllers={"base": {"linear_x_max_mps": 0.25, "linear_y_max_mps": 0, "angular_z_max_rad_s": 0.5}},
    ))
    started, release = Event(), Event()
    original_connect = atlas.connect_channel

    def slow_connect(**kwargs):
        if kwargs["provider_id"] == "slow_cam":
            started.set()
            assert release.wait(2)
        return original_connect(**kwargs)

    try:
        caps.refresh()
        twist_id = instance_id("base", TWIST)
        cam_id = instance_id("slow_cam", RGB)
        caps.publish(twist_id, 0.1, 0.0, owner="driver")

        atlas.connect_channel = slow_connect
        opener = Thread(target=caps.activate, args=(cam_id,), daemon=True)
        opener.start()
        assert started.wait(1)

        t0 = time.monotonic()
        caps.publish(twist_id, 0.2, 0.1, owner="driver")
        elapsed = time.monotonic() - t0
        assert elapsed < 0.2
        assert atlas.channels["base", TWIST][-1].commands[-1] == {
            "linear": {"x": 0.2, "y": 0.0},
            "angular": {"z": 0.1},
        }
    finally:
        release.set()
        caps.close()
