import asyncio
import io
import threading
from concurrent.futures import ThreadPoolExecutor
import struct
import math
import time
from array import array
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, patch

import grpc
import httpx
from PIL import Image

from client_gateway.app import create_app
from client_gateway.capabilities import (
    CommandError, ODOM, RGB, TWIST, Capabilities, instance_id,
)
from client_gateway.config import GatewayConfig
from client_gateway.rendering import _depth_color, depth_image, jpeg, occupancy_grid
from robonix_api.atlas import _Atlas
from robonix_api.atlas_types import Capability, CapabilityProvider, ContractDescriptor, FieldSpec, Kind, LifecycleState, Transport


class FakeChannel:
    channel_id = "test"

    def __init__(self):
        self.closed = False
        self.commands = []

    def subscribe(self, callback):
        self.callback = callback

    def publish(self, message):
        self.commands.append(message)

    def close(self, *, timeout):
        self.closed = True


class FakeAtlas:
    def __init__(self):
        self.providers = []
        self.channels = {}
        self.failed = False
        self.extra_contracts = []
        self.missing_types = set()

    def list_contracts(self, prefix, *, timeout=None, raise_on_error=False):
        if self.failed:
            raise TimeoutError()
        contracts = [
            ContractDescriptor(RGB, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/Image"),
            ContractDescriptor(ODOM, "1", mode="topic_out", io_msg_type="nav_msgs/msg/Odometry"),
            ContractDescriptor(TWIST, "1", mode="topic_in", io_msg_type="geometry_msgs/msg/Twist"),
            *self.extra_contracts,
        ]
        return [contract for contract in contracts if contract.id.startswith(prefix)]

    def query(self, **kwargs):
        return self.providers

    def connect_channel(self, *, provider_id, contract_id, **kwargs):
        if contract_id in self.missing_types:
            raise ModuleNotFoundError("missing_msgs")
        channel = FakeChannel()
        self.channels.setdefault((provider_id, contract_id), []).append(channel)
        return channel


def provider(id, *contracts):
    return CapabilityProvider(id, Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE,
                              registration_id="first", capabilities=tuple(
                                  Capability(id, Kind.PRIMITIVE, contract, Transport.ROS2)
                                  for contract in contracts))


def activate(caps, provider_id, *contracts):
    """Sources are lazy: tests opt in per source they exercise."""
    for contract in contracts:
        caps.activate(instance_id(provider_id, contract))


def image(rgb):
    return SimpleNamespace(encoding="rgb8", width=4, height=4, step=14,
                           data=(bytes(rgb) * 4 + b"\0\0") * 4)


class TestCapabilities(unittest.IsolatedAsyncioTestCase):
    async def test_watchdog_stops_while_default_executor_is_busy(self):
        atlas = FakeAtlas()
        atlas.providers = [provider("base", TWIST)]
        caps = Capabilities(atlas, "test", GatewayConfig(command_timeout_s=0.2, controllers={
            "base": {"linear_x_max_mps": 0.25, "linear_y_max_mps": 0, "angular_z_max_rad_s": 0.5}}))
        self.addCleanup(caps.close)
        caps.refresh()
        loop = asyncio.get_running_loop()
        loop.set_default_executor(ThreadPoolExecutor(max_workers=1))
        release = threading.Event()
        started = asyncio.Event()

        def wait_for_stream_item():
            loop.call_soon_threadsafe(started.set)
            release.wait()

        busy = loop.run_in_executor(None, wait_for_stream_item)
        stop = asyncio.Event()
        monitor = asyncio.create_task(caps.monitor_controls(stop))
        try:
            await asyncio.wait_for(started.wait(), timeout=1)
            caps.publish(instance_id("base", TWIST), 0.1, 0, "test")
            commands = atlas.channels["base", TWIST][0].commands
            deadline = loop.time() + 1
            while len(commands) < 2 and loop.time() < deadline:
                await asyncio.sleep(0.01)
            self.assertEqual([cmd["linear"]["x"] for cmd in commands], [0.1, 0.0])
        finally:
            release.set()
            stop.set()
            await asyncio.gather(busy, monitor)

    async def test_lateral_commands_require_configured_limit_and_watchdog_stops_all_axes(self):
        atlas = FakeAtlas()
        atlas.providers = [provider("omni", TWIST), provider("diff", TWIST)]
        config = GatewayConfig(controllers={"omni": {"linear_x_max_mps": 0.25,
            "linear_y_max_mps": 0.2, "angular_z_max_rad_s": 0.5}})
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway",
                                     headers={"X-Robonix-Control-ID": "test"}) as client:
            omni = instance_id("omni", TWIST)
            diff = instance_id("diff", TWIST)
            path = f"/api/v1/controllers/{omni}/command"
            body = {"linear_x": 0.0, "linear_y": 0.15, "angular_z": 0.0}
            self.assertEqual((await client.post(path, json=body)).status_code, 204)
            channel = atlas.channels["omni", TWIST][0]
            self.assertEqual(channel.commands[-1], {"linear": {"x": 0.0, "y": 0.15}, "angular": {"z": 0.0}})
            self.assertEqual((await client.post(path, json={**body, "linear_y": 0.21})).status_code, 422)
            self.assertEqual((await client.post(f"/api/v1/controllers/{diff}/command", json=body)).status_code, 403)
            caps.controls.active['omni'].deadline = 0
            caps.expire_controls()
            self.assertEqual(channel.commands[-1], {"linear": {"x": 0.0, "y": 0.0}, "angular": {"z": 0.0}})

    async def test_chassis_and_quadruped_movement_remain_controllers(self):
        atlas = FakeAtlas()
        ids = [(f"robonix/primitive/{kind}/twist_in", "topic_in", Transport.ROS2)
               for kind in ("chassis", "quadruped")]
        ids += [(f"robonix/primitive/{kind}/move", "rpc", Transport.GRPC)
                for kind in ("chassis", "quadruped")]
        atlas.extra_contracts = [ContractDescriptor(contract, "1", mode=mode,
            io_msg_type="geometry_msgs/msg/Twist" if mode == "topic_in" else "")
            for contract, mode, transport in ids]
        atlas.providers = [CapabilityProvider(
            f"provider_{index}", Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE,
            registration_id="first", capabilities=(Capability(
                f"provider_{index}", Kind.PRIMITIVE, contract, transport),))
            for index, (contract, mode, transport) in enumerate(ids)]
        caps = Capabilities(atlas, "test", GatewayConfig())
        self.addCleanup(caps.close)
        caps.refresh()
        controllers = {entry["contract_id"]: entry for entry in caps.catalog()["controllers"]}
        self.assertEqual(set(controllers), {contract for contract, _, _ in ids})
        for contract, mode, _ in ids:
            entry = controllers[contract]
            self.assertEqual(entry["control_mode"], "twist" if mode == "topic_in" else "move")
            self.assertTrue(entry["command_path"].endswith("/command" if mode == "topic_in" else "/move"))
            self.assertEqual(entry["status"], "unavailable")
            self.assertEqual(entry["reason"], "Controller limits are not configured")

    async def test_bounded_grpc_move_discovery_validation_and_request(self):
        atlas = FakeAtlas()
        move_id = "robonix/primitive/chassis/move"
        atlas.extra_contracts = [ContractDescriptor(move_id, "1", mode="rpc",
                                                    io_srv_type="chassis/srv/ExecuteMoveCommand")]
        move_provider = CapabilityProvider("chassis", Kind.PRIMITIVE, "test",
            state=LifecycleState.ACTIVE, registration_id="first",
            capabilities=(Capability("chassis", Kind.PRIMITIVE, move_id, Transport.GRPC),))
        atlas.providers = [move_provider]

        class GrpcChannel(FakeChannel):
            def __init__(self):
                super().__init__()
                self.calls = []

            def call(self, request, *, timeout):
                self.calls.append((request, timeout))
                return SimpleNamespace(status=SimpleNamespace(data='{"status":"done"}'))

        channel = GrpcChannel()
        atlas.connect_channel = lambda **kwargs: channel
        config = GatewayConfig(move_limits={"chassis": {"forward_m": 0.1, "rotate_deg": 15}})
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        controller = caps.catalog()["controllers"][0]
        self.assertEqual(controller["kind"], "move")
        self.assertEqual(controller["control_mode"], "move")
        self.assertEqual(controller["steps"], {"forward_m": 0.1, "rotate_deg": 15.0})
        with self.assertRaises(CommandError):
            caps.move(controller["id"], 0.11, 0, owner="test")
        with self.assertRaises(CommandError):
            caps.move(controller["id"], 0.1, 15, owner="test")
        caps.move(controller["id"], -0.1, 0, owner="test")
        request, timeout = channel.calls[0]
        self.assertEqual(request["command"]["forward_m"], -0.1)
        self.assertEqual(request["command"]["rotate_deg"], 0)
        self.assertGreater(timeout, 0)
        self.assertTrue(channel.closed)
        channel.closed = False
        with patch.object(channel, "call", side_effect=TimeoutError("provider did not reply")):
            with self.assertRaises(CommandError) as error:
                caps.move(controller["id"], 0.1, 0, owner="test")
        self.assertEqual(error.exception.status, 503)
        self.assertTrue(channel.closed)

    async def test_bounded_move_id_is_deployment_bound_and_replays_acknowledged_result(self):
        atlas = FakeAtlas()
        contract = "robonix/primitive/chassis/move"
        atlas.extra_contracts = [ContractDescriptor(
            contract, "1", mode="rpc", io_srv_type="chassis/srv/ExecuteMoveCommand",
        )]
        atlas.providers = [
            CapabilityProvider(name, Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE, registration_id="first",
                               capabilities=(Capability(name, Kind.PRIMITIVE, contract, Transport.GRPC),))
            for name in ("base", "locked")
        ]
        channel = FakeChannel()
        channel.call = lambda *_args, **_kwargs: {"status": {"data": '{"status":"done"}'}}
        atlas.connect_channel = lambda **_kwargs: channel
        config = GatewayConfig(move_limits={"base": {"forward_m": 0.1, "rotate_deg": 15}})
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway",
                                     headers={"X-Robonix-Control-ID": "driver"}) as client:
            catalog = (await client.get("/api/v1/catalog")).json()
            move = f"/api/v1/controllers/{instance_id('base', contract)}/move"
            locked = f"/api/v1/controllers/{instance_id('locked', contract)}/move"
            body = {"request_id": f"{time.time_ns() // 1_000_000}-{'a' * 32}",
                    "deployment_id": catalog["deployment_id"], "forward_m": 0.1}
            with patch.object(channel, "call", wraps=channel.call) as called:
                self.assertEqual((await client.post(locked, json=body)).status_code, 403)
                self.assertEqual((await client.post(move, json={**body, "deployment_id": "previous"})).status_code, 409)
                with patch.object(channel, "close", side_effect=OSError("close failed")):
                    self.assertEqual((await client.post(move, json=body)).status_code, 204)
                    self.assertEqual((await client.post(move, json=body)).status_code, 204)
                self.assertEqual((await client.post(move, json={**body, "forward_m": 0.05})).status_code, 409)
                self.assertEqual((await client.post(move, json=body, headers={"X-Robonix-Control-ID": "other"})).status_code, 409)
                expired = {**body, "request_id": f"{int(body['request_id'].split('-')[0]) - 301_000}-{'a' * 32}"}
                self.assertEqual((await client.post(move, json=expired)).status_code, 422)
                self.assertEqual(called.call_count, 1)
            self.assertIn(channel, caps.retired)

    async def test_pointcloud2_keeps_complete_binary_payload_and_layout(self):
        atlas = FakeAtlas()
        pointcloud = "demo/primitive/mapping/pointcloud"
        atlas.extra_contracts = [ContractDescriptor(
            pointcloud, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/PointCloud2",
        )]
        atlas.providers = [provider("mapper", pointcloud)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "mapper", pointcloud)
        payload = b"".join(struct.pack("<fffI", x, y, z, 0xFFFFFFFF)
                           for x, y, z in [(1.0, 2.0, 0.0), (3.0, 4.0, 5.0)])
        channel = atlas.channels["mapper", pointcloud][0]
        channel.callback(SimpleNamespace(
            width=2, height=1, point_step=16, row_step=32, is_bigendian=False,
            is_dense=True, data=payload,
            fields=[SimpleNamespace(name=name, offset=offset, datatype=7, count=1)
                    for name, offset in [("x", 0), ("y", 4), ("z", 8)]],
        ))
        caps.refresh()
        source = caps.catalog()["sources"][0]
        self.assertEqual(source["kind"], "pointcloud")
        self.assertEqual(source["binary_layout"]["data_size"], len(payload))
        self.assertEqual(source["binary_layout"]["point_step"], 16)
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                                     base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            metadata = (await client.get(source["snapshot_path"])).json()
            binary = await client.get(source["binary_path"])
            self.assertEqual(metadata["data_size"], len(payload))
            self.assertEqual(binary.content, payload)
            self.assertEqual(binary.headers["content-type"], "application/octet-stream")

    async def test_compressed_scan_grid_and_joint_sources(self):
        atlas = FakeAtlas()
        compressed = "demo/camera/compressed"
        scan = "demo/lidar/scan"
        grid = "demo/map/grid"
        joints = "demo/arm/joints"
        atlas.extra_contracts = [
            ContractDescriptor(compressed, "1", mode="topic_out",
                               io_msg_type="sensor_msgs/msg/CompressedImage"),
            ContractDescriptor(scan, "1", mode="topic_out",
                               io_msg_type="sensor_msgs/msg/LaserScan"),
            ContractDescriptor(grid, "1", mode="topic_out",
                               io_msg_type="nav_msgs/msg/OccupancyGrid"),
            ContractDescriptor(joints, "1", mode="topic_out",
                               io_msg_type="sensor_msgs/msg/JointState"),
        ]
        atlas.providers = [provider("demo", compressed, scan, grid, joints)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "demo", compressed, scan, grid, joints)
        output = io.BytesIO()
        Image.new("RGB", (2, 2), (255, 0, 0)).save(output, format="JPEG")
        jpeg_bytes = output.getvalue()
        atlas.channels["demo", compressed][0].callback(
            SimpleNamespace(format="rgb8; jpeg compressed bgr8", data=jpeg_bytes))
        atlas.channels["demo", scan][0].callback(SimpleNamespace(
            angle_min=-1.0, angle_max=1.0, angle_increment=0.5,
            range_min=0.1, range_max=10.0, ranges=[1.0, 2.0, 3.0], intensities=[]))
        atlas.channels["demo", grid][0].callback(SimpleNamespace(
            info=SimpleNamespace(
                width=2, height=2, resolution=0.5,
                origin=SimpleNamespace(
                    position=SimpleNamespace(x=1.0, y=2.0, z=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
            ),
            data=[-1, 0, 50, 100],
        ))
        atlas.channels["demo", joints][0].callback(SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2)),
            name=["a", "b"], position=[0.1, 0.2],
            velocity=[0.0, 0.0], effort=[1.0, 2.0],
        ))
        caps.refresh()
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                                     base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            sources = {source["kind"]: source for source in
                       (await client.get("/api/v1/catalog")).json()["sources"]}
            self.assertEqual(set(sources), {"rgb", "scan2d", "occupancy_grid", "joints"})
            self.assertEqual(sources["rgb"]["stream_path"].endswith("/stream"), True)
            scan_source = sources["scan2d"]
            metadata = (await client.get(scan_source["snapshot_path"])).json()
            self.assertEqual(metadata["binary_layout"]["ranges_count"], 3)
            scan_binary = await client.get(scan_source["binary_path"])
            self.assertEqual(struct.unpack("<3f", scan_binary.content), (1.0, 2.0, 3.0))
            grid_source = sources["occupancy_grid"]
            grid_binary = await client.get(grid_source["binary_path"])
            self.assertEqual(grid_source["binary_layout"]["width"], 2)
            self.assertEqual(list(grid_binary.content), [255, 0, 50, 100])
            joint_source = sources["joints"]
            joint_sample = (await client.get(joint_source["snapshot_path"])).json()
            self.assertEqual(joint_sample["names"], ["a", "b"])
            self.assertEqual(joint_sample["positions"], [0.1, 0.2])
            compressed_source = sources["rgb"]
            image_response = await client.get(compressed_source["snapshot_path"])
            self.assertEqual(image_response.content, jpeg_bytes)
            self.assertEqual(image_response.headers["content-type"], "image/jpeg")

    async def test_link_provider_lifecycle_and_atlas_failure_retains_confirmed_directory(self):
        atlas = FakeAtlas()
        config = GatewayConfig(fixed_links=[{
            "owner_id": "demo.package", "name": "viewer", "title": "Viewer",
            "provider_id": "demo", "upstream_url": "http://camera/viewer/",
        }])
        caps = Capabilities(atlas, "test", config)
        app = create_app(config, caps)
        self.addCleanup(caps.close)
        active = provider("demo", RGB)
        atlas.providers = [active]

        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                                     base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            self.assertEqual((await client.get("/api/v1/links")).json()["links"], [])
            caps.refresh()
            self.assertEqual(len((await client.get("/api/v1/links")).json()["links"]), 1)
            atlas.providers = [replace(active, state=LifecycleState.INACTIVE)]
            caps.refresh()
            self.assertEqual((await client.get("/api/v1/links")).json()["links"], [])
            atlas.providers = [active]
            caps.refresh()
            self.assertEqual(len((await client.get("/api/v1/links")).json()["links"]), 1)
            atlas.failed = True
            caps.refresh()
            self.assertFalse((await client.get("/api/v1/catalog")).json()["discovery_ok"])
            self.assertEqual(len((await client.get("/api/v1/links")).json()["links"]), 1)

    async def test_atlas_rpc_failure_keeps_active_sources_until_confirmed_empty(self):
        for method, rpc in (("query", "Query"), ("list_contracts", "ListContracts")):
            with self.subTest(rpc=rpc):
                atlas = FakeAtlas()
                atlas.providers = [provider("camera", RGB)]
                caps = Capabilities(atlas, "test", GatewayConfig())
                self.addCleanup(caps.close)
                caps.refresh()
                entry = caps.activate(instance_id("camera", RGB))
                channel = entry.channel
                channel.callback(image([255, 0, 0]))

                sdk = _Atlas()
                sdk._pb = SimpleNamespace(QueryRequest=SimpleNamespace, ListContractsRequest=SimpleNamespace)
                sdk._kind_enum = Mock(return_value=0)
                sdk._transport_enum = Mock(return_value=0)
                fail = Mock(side_effect=grpc.RpcError("Atlas unavailable"))
                sdk._stub = SimpleNamespace(**{rpc: fail})
                with patch.object(atlas, method, getattr(sdk, method)):
                    caps.refresh()
                fail.assert_called_once()
                self.assertFalse(caps.discovery_ok)
                self.assertIs(caps.source(entry.id), entry)
                self.assertEqual(caps.catalog()["sources"][0]["id"], entry.id)
                self.assertFalse(channel.closed)

                atlas.providers = []
                caps.refresh()
                self.assertTrue(caps.discovery_ok)
                self.assertIsNone(caps.source(entry.id))
                self.assertTrue(channel.closed)

    async def test_binary_response_carries_its_own_layout_during_source_changes(self):
        contract = "demo/primitive/map/grid"
        atlas = FakeAtlas()
        atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="topic_out",
            io_msg_type="nav_msgs/msg/OccupancyGrid")]
        atlas.providers = [provider("mapper", contract)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "mapper", contract)
        ident = instance_id("mapper", contract)
        entry = caps.source(ident)
        def publish(width, values):
            entry.last_sample = float("-inf")
            info = SimpleNamespace(width=width, height=1, resolution=.05,
                origin=SimpleNamespace(position=SimpleNamespace(x=0,y=0,z=0),
                                       orientation=SimpleNamespace(x=0,y=0,z=0,w=1)))
            atlas.channels["mapper", contract][0].callback(SimpleNamespace(info=info, data=array("b", values),
                header=SimpleNamespace(frame_id="map", stamp=SimpleNamespace(sec=123,nanosec=456))))
        publish(2, [0,100])
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(config,caps)), base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            path = f"/api/v1/sources/{ident}"
            metadata = (await client.get(path + "/snapshot")).json()
            self.assertEqual(metadata["binary_layout"]["width"],2)
            old_sample = entry.view.sample
            publish(3, [-1,50,100])
            response = await client.get(path + "/binary")
            layout = __import__("json").loads(response.headers["x-gateway-layout"])
            self.assertEqual(layout["width"],3)
            self.assertEqual(layout["frame_id"],"map")
            self.assertEqual(layout["stamp"],{"sec":123,"nanosec":456})
            self.assertEqual(len(response.content),layout["width"] * layout["height"])
            self.assertGreater(int(response.headers["x-gateway-sequence"]),metadata["sequence"])
            self.assertEqual(old_sample.layout["width"],2)
            self.assertEqual(old_sample.payload,bytes([0,100]))

    def test_depth_images_with_padding_and_invalid_pixels(self):
        for encoding, format_code, endian in (("32FC1", "f", "<"), ("16UC1", "H", ">")):
            values = (1, 2, float("nan"), 4) if format_code == "f" else (100, 200, 0, 400)
            rows = [struct.pack(endian + format_code * 2, *values[index:index + 2]) + b"\0\0"
                    for index in (0, 2)]
            message = SimpleNamespace(encoding=encoding, width=2, height=2,
                                      step=len(rows[0]), data=b"".join(rows),
                                      is_bigendian=endian == ">")
            image = Image.open(io.BytesIO(jpeg(message)))
            self.assertEqual(image.size, (2, 2))
            self.assertEqual(image.format, "JPEG")

    def test_depth_preview_colourises_like_the_per_pixel_ramp(self):
        width = height = 16
        # A block of invalid pixels, then the ramp's two ends on flat areas so
        # JPEG compression stays within a few levels.
        rows = [[0 if (x < 4 and y < 4) else 100 if x < 8 else 200 for x in range(width)]
                for y in range(height)]
        packed = b"".join(struct.pack(">" + "H" * width, *row) + b"\0\0" for row in rows)
        message = SimpleNamespace(encoding="16UC1", width=width, height=height, step=width * 2 + 2,
                                  data=packed, is_bigendian=True)
        preview, raw, layout = depth_image(message)
        self.assertEqual(raw, packed)
        self.assertEqual((layout["min"], layout["max"]), (0.1, 0.2))
        self.assertEqual((layout["unit"], layout["value_scale"]), ("m", 0.001))
        image = Image.open(io.BytesIO(preview)).convert("RGB")
        for (x, y), expected in (((6, 9), _depth_color(0.0)), ((13, 9), _depth_color(1.0)), ((1, 1), (0, 0, 0))):
            for channel, target in zip(image.getpixel((x, y)), expected):
                self.assertLessEqual(abs(channel - target), 16)

    def test_occupancy_grid_passes_int8_arrays_through(self):
        info = SimpleNamespace(width=4, height=1, resolution=0.05,
                               origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                                      orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
        payload, layout = occupancy_grid(SimpleNamespace(info=info, data=array("b", [-1, 0, 50, 100])))
        self.assertEqual(payload, bytes([255, 0, 50, 100]))
        self.assertEqual(layout["width"], 4)

    async def test_camera_frames_are_encoded_only_when_requested(self):
        atlas = FakeAtlas()
        atlas.providers = [provider("cam", RGB)]
        caps = Capabilities(atlas, "test", GatewayConfig())
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "cam", RGB)
        entry = caps.instances[instance_id("cam", RGB)]
        frame = image([255, 0, 0])
        atlas.channels["cam", RGB][0].callback(frame)
        # The frame arrived but nobody asked for it: nothing was encoded yet.
        self.assertIs(entry.view.sample[1], frame)
        self.assertIsNone(entry.view.encoded[0])
        encoded = entry.view.camera_frame(entry.view.sample)
        self.assertTrue(encoded.startswith(b"\xff\xd8"))
        self.assertIs(entry.view.camera_frame(entry.view.sample), encoded)
        broken = image([0, 0, 0])
        broken.encoding = "bogus"
        # Past the frame throttle, otherwise the second frame is dropped on arrival.
        entry.last_sample = float("-inf")
        atlas.channels["cam", RGB][0].callback(broken)
        self.assertIsNone(entry.view.camera_frame(entry.view.sample))
        self.assertEqual(entry.status(True), "unavailable")
        self.assertEqual(entry.public(True)["reason"], "Sample could not be decoded")

    async def test_source_sample_state_survives_idle_release(self):
        atlas = FakeAtlas()
        camera = provider("camera", RGB)
        atlas.providers = [camera, provider("base", TWIST)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        ident = instance_id("camera", RGB)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(config, caps)),
                                     base_url="http://gateway") as client:
            async def source():
                response = await client.get("/api/v1/catalog")
                return response.json()["sources"][0]

            first = await source()
            self.assertEqual((first["status"], first["sample_state"]), ("idle", "never_received"))
            self.assertIsNone(first["last_sample_age_s"])
            entry = caps.activate(ident)
            waiting = await source()
            self.assertEqual((waiting["status"], waiting["sample_state"]), ("waiting", "never_received"))

            channel = atlas.channels["camera", RGB][0]
            channel.callback(SimpleNamespace(data=0))
            invalid = await source()
            self.assertEqual(invalid["sample_state"], "invalid")
            self.assertGreaterEqual(invalid["last_sample_age_s"], 0)
            self.assertIsNone(invalid["sample_age_s"])

            entry.last_sample = float("-inf")
            channel.callback(image([0, 255, 0]))
            available = await source()
            self.assertEqual((available["status"], available["sample_state"]), ("ready", "available"))
            self.assertGreaterEqual(available["sample_age_s"], 0)

            entry.last_access = 0
            caps.expire_idle()
            expired = await source()
            self.assertTrue(channel.closed)
            self.assertEqual((expired["status"], expired["sample_state"]), ("idle", "expired"))
            self.assertIsNone(expired["sample_age_s"])
            self.assertGreaterEqual(expired["last_sample_age_s"], available["sample_age_s"])
            caps.activate(ident)
            self.assertEqual((await source())["sample_state"], "expired")
            error = await client.get(expired["snapshot_path"])
            self.assertEqual(error.status_code, 503)
            self.assertEqual(error.json()["sample_state"], "expired")
            self.assertEqual(error.json()["detail"], "The last sample has expired")
            controller_id = instance_id("base", TWIST)
            controller = await client.get(f"/api/v1/sources/{controller_id}/snapshot")
            self.assertEqual(controller.status_code, 503)
            self.assertIsNone(controller.json()["sample_state"])
            atlas.channels["camera", RGB][-1].callback(image([0, 0, 255]))
            self.assertEqual((await source())["sample_state"], "available")

            atlas.providers = [replace(camera, registration_id="replacement")]
            caps.refresh()
            self.assertEqual((await source())["sample_state"], "never_received")

    async def test_depth_imu_and_pose_sources(self):
        atlas = FakeAtlas()
        depth = "robonix/primitive/camera/depth"
        imu_id = "robonix/primitive/imu/imu"
        pose_id = "robonix/service/map/pose"
        atlas.extra_contracts = [
            ContractDescriptor(depth, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/Image"),
            ContractDescriptor(imu_id, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/Imu"),
            ContractDescriptor(pose_id, "1", mode="topic_out",
                               io_msg_type="geometry_msgs/msg/PoseWithCovarianceStamped"),
        ]
        atlas.providers = [provider("sensors", depth, imu_id, pose_id)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "sensors", depth, imu_id, pose_id)

        raw_depth = b"".join(struct.pack("<HH", value, value) for value in (100, 200, 300, 400))
        atlas.channels["sensors", depth][0].callback(SimpleNamespace(
            encoding="16UC1", width=2, height=2, step=4, data=raw_depth, is_bigendian=False))
        atlas.channels["sensors", imu_id][0].callback(SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2), frame_id="imu_link"),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            angular_velocity=SimpleNamespace(x=0.1, y=0.2, z=0.3),
            linear_acceleration=SimpleNamespace(x=0.0, y=0.0, z=9.8),
            orientation_covariance=[1.0] * 9,
            angular_velocity_covariance=[2.0] * 9,
            linear_acceleration_covariance=[3.0] * 9,
        ))
        atlas.channels["sensors", pose_id][0].callback(SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=3, nanosec=4), frame_id="map"),
            pose=SimpleNamespace(
                pose=SimpleNamespace(
                    position=SimpleNamespace(x=1.0, y=2.0, z=3.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                ),
                covariance=[0.1] * 36,
            ),
        ))
        caps.refresh()
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                                     base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            sources = {source["kind"]: source for source in
                       (await client.get("/api/v1/catalog")).json()["sources"]}
            self.assertEqual(set(sources), {"depth", "imu", "pose"})

            depth_source = sources["depth"]
            self.assertEqual(depth_source["data_type"], "sensor_msgs/msg/Image")
            self.assertEqual(depth_source["binary_layout"]["encoding"], "16UC1")
            preview = await client.get(depth_source["snapshot_path"])
            self.assertEqual(preview.headers["content-type"], "image/jpeg")
            self.assertEqual(Image.open(io.BytesIO(preview.content)).size, (2, 2))
            binary = await client.get(depth_source["binary_path"])
            self.assertEqual(binary.content, raw_depth)

            imu_sample = (await client.get(sources["imu"]["snapshot_path"])).json()
            self.assertEqual(imu_sample["frame_id"], "imu_link")
            self.assertEqual(imu_sample["linear_acceleration"]["z"], 9.8)
            self.assertEqual(sources["imu"]["ws_path"].endswith("/ws"), True)

            pose_sample = (await client.get(sources["pose"]["snapshot_path"])).json()
            self.assertEqual(pose_sample["frame_id"], "map")
            self.assertEqual(pose_sample["position"], {"x": 1.0, "y": 2.0, "z": 3.0})
            self.assertEqual(len(pose_sample["covariance"]), 36)

    async def test_action_and_navigation_invoke(self):
        atlas = FakeAtlas()
        action_id = "robonix/primitive/chassis/enable"
        nav_id = "robonix/service/navigation/navigate"
        atlas.extra_contracts = [
            ContractDescriptor(action_id, "1", mode="rpc"),
            ContractDescriptor(nav_id, "1", mode="rpc",
                               srv_request_fields=(FieldSpec("goal", "geometry_msgs/PoseStamped"),)),
        ]
        atlas.providers = [provider("body", action_id, nav_id)]

        class ActionChannel(FakeChannel):
            def __init__(self):
                super().__init__()
                self.calls = []

            def call(self, request, *, timeout):
                self.calls.append((request, timeout))
                return {"success": True, "detail": "ok"}

        channel = ActionChannel()
        atlas.connect_channel = lambda **kwargs: channel
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        self.assertNotIn("actions", caps.catalog())
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway") as client:
            for contract in (action_id, nav_id):
                ident = instance_id("body", contract)
                response = await client.post(f"/api/v1/actions/{ident}/invoke", json={})
                self.assertEqual(response.status_code, 404)
            self.assertEqual(channel.calls, [])

    async def test_read_queries_and_snapshot_rpc(self):
        atlas = FakeAtlas()
        scene_id = "robonix/system/scene/list_objects"
        snapshot_id = "robonix/primitive/camera/snapshot"
        driver_id = "robonix/primitive/camera/driver"
        remember_id = "robonix/service/memory/remember"
        atlas.extra_contracts = [
            ContractDescriptor(scene_id, "1", mode="rpc"),
            ContractDescriptor(snapshot_id, "1", mode="rpc"),
            ContractDescriptor(driver_id, "1", mode="rpc"),
            ContractDescriptor(remember_id, "1", mode="rpc"),
        ]
        atlas.providers = [provider("scene", scene_id, snapshot_id, driver_id, remember_id)]

        class QueryChannel(FakeChannel):
            def __init__(self):
                super().__init__()
                self.response = None

            def call(self, request, *, timeout):
                return self.response

        channel = QueryChannel()
        atlas.connect_channel = lambda **kwargs: channel
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        queries = {entry["contract_id"]: entry for entry in caps.catalog()["queries"]}
        self.assertEqual(set(queries), {scene_id, snapshot_id})
        self.assertIn("snapshot_path", queries[snapshot_id])
        self.assertNotIn("rpcs", caps.catalog())
        channel.response = {"objects": []}
        self.assertEqual(caps.invoke(queries[scene_id]["id"], {}), {"objects": []})
        with self.assertRaises(CommandError):
            caps.invoke(instance_id("scene", remember_id), {"content": "x"})
        channel.response = SimpleNamespace(image=image([255, 0, 0]))
        result = caps.snapshot_query(queries[snapshot_id]["id"])
        self.assertEqual(result["media_type"], "image/jpeg")
        self.assertTrue(result["body"].startswith(b"\xff\xd8"))
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                                     base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            response = await client.get(queries[snapshot_id]["snapshot_path"])
            self.assertEqual(response.status_code, 200)
            self.assertEqual(response.headers["content-type"], "image/jpeg")
            self.assertTrue(response.content.startswith(b"\xff\xd8"))
            response = await client.post(queries[scene_id]["invoke_path"], json={})
            self.assertEqual(response.status_code, 200)

    async def test_generic_topic_input_publish_and_rate_limit(self):
        atlas = FakeAtlas()
        input_id = "robonix/primitive/arm/joint_command"
        atlas.extra_contracts = [ContractDescriptor(
            input_id, "1", mode="topic_in", io_msg_type="sensor_msgs/msg/JointState",
            msg_fields=(FieldSpec("name", "string", is_array=True),
                        FieldSpec("position", "float64", is_array=True)),
        )]
        atlas.providers = [provider("arm", input_id)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        self.assertNotIn("inputs", caps.catalog())
        ident = instance_id("arm", input_id)
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway") as client:
            response = await client.post(f"/api/v1/inputs/{ident}/publish", json={})
            self.assertEqual(response.status_code, 404)

    async def test_custom_read_contracts_require_explicit_configuration(self):
        atlas = FakeAtlas()
        rpc_id = "custom/get_and_reset"
        stream_id = "custom/stream"
        atlas.extra_contracts = [ContractDescriptor(rpc_id, "1", mode="rpc"),
                                 ContractDescriptor(stream_id, "1", mode="rpc_server_stream")]
        atlas.providers = [CapabilityProvider(
            "custom", Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE,
            registration_id="first", capabilities=(
                Capability("custom", Kind.PRIMITIVE, rpc_id, Transport.GRPC),
                Capability("custom", Kind.PRIMITIVE, stream_id, Transport.GRPC)))]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        self.assertEqual(caps.catalog()["queries"], [])
        self.assertEqual(caps.catalog()["streams"], [])
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway") as client:
            ident = instance_id("custom", rpc_id)
            self.assertEqual((await client.post(f"/api/v1/actions/{ident}/invoke", json={})).status_code, 404)
        config.read_only_contracts.update({rpc_id, stream_id})
        caps.refresh()
        self.assertEqual([entry["contract_id"] for entry in caps.catalog()["queries"]], [rpc_id])
        self.assertEqual([entry["contract_id"] for entry in caps.catalog()["streams"]], [stream_id])

    async def test_server_stream_discovery_and_websocket(self):
        from fastapi.testclient import TestClient

        atlas = FakeAtlas()
        stream_id = "robonix/system/vitals/stream"
        atlas.extra_contracts = [ContractDescriptor(
            stream_id, "1", mode="rpc_server_stream",
            srv_request_fields=(FieldSpec("interval_ms", "uint32"),),
        )]
        atlas.providers = [CapabilityProvider(
            "vitals", Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE,
            registration_id="first",
            capabilities=(Capability("vitals", Kind.PRIMITIVE, stream_id, Transport.GRPC),))]

        class StreamChannel(FakeChannel):
            def __init__(self):
                super().__init__()
                self.requests = []

            def call(self, request, *, timeout):
                self.requests.append(request)
                return iter([{"value": 1}, {"value": 2}])

        channel = StreamChannel()
        atlas.connect_channel = lambda **kwargs: channel
        config = GatewayConfig(read_only_contracts={stream_id})
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        streams = caps.catalog()["streams"]
        self.assertEqual(len(streams), 1)
        self.assertEqual(streams[0]["stream_mode"], "rpc_server_stream")
        self.assertEqual(streams[0]["request_fields"][0]["name"], "interval_ms")
        app = create_app(config, caps)
        with TestClient(app) as client:
            with client.websocket_connect(streams[0]["stream_path"]) as websocket:
                websocket.send_json({"interval_ms": 10})
                self.assertEqual(websocket.receive_json(), {"value": 1})
                self.assertEqual(websocket.receive_json(), {"value": 2})
                # Observe server completion before checking its channel cleanup.
                self.assertEqual(websocket.receive()["type"], "websocket.close")
        self.assertEqual(channel.requests, [{"interval_ms": 10}])
        self.assertTrue(channel.closed)

    async def test_duplicate_transports_prefer_grpc(self):
        atlas = FakeAtlas()
        contract = "robonix/system/demo/set_mode"
        atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="rpc")]
        atlas.providers = [CapabilityProvider(
            "demo", Kind.SERVICE, "test", state=LifecycleState.ACTIVE,
            registration_id="first",
            capabilities=(
                Capability("demo", Kind.SERVICE, contract, Transport.MCP),
                Capability("demo", Kind.SERVICE, contract, Transport.GRPC),
            ))]
        caps = Capabilities(atlas, "test", GatewayConfig())
        self.addCleanup(caps.close)
        caps.refresh()
        matching = [entry for entry in caps.instances.values() if entry.binding.contract_id == contract]
        self.assertEqual(len(matching), 1)
        self.assertEqual(matching[0].binding.transport, Transport.GRPC)

    def test_jsonable_converts_generated_mcp_messages(self):
        class Message:
            def to_dict(self):
                return {"datetime": "2026-11-28T21:48:28+08:00"}

        self.assertEqual(Capabilities.jsonable(Message()),
                         {"datetime": "2026-11-28T21:48:28+08:00"})

    def test_jpeg_encoded_image_passes_through(self):
        buffer = io.BytesIO()
        Image.new("RGB", (2, 2), (255, 0, 0)).save(buffer, format="JPEG")
        data = buffer.getvalue()
        message = SimpleNamespace(encoding="jpeg", width=2, height=2, step=len(data),
                                  is_bigendian=0, data=data)
        self.assertEqual(jpeg(message), data)

    async def test_shared_sources_reconnect_and_commands(self):
        atlas = FakeAtlas()
        config = GatewayConfig(controllers={"chassis": {
            "linear_x_max_mps": 0.25, "linear_y_max_mps": 0, "angular_z_max_rad_s": 0.5}})
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        a, b, chassis = provider("a", RGB), provider("b", RGB), provider("chassis", ODOM, TWIST)
        atlas.providers = [a, b, chassis, provider("defaulted", TWIST)]
        caps.refresh()
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            ident = instance_id("a", RGB)
            path = f"/api/v1/sources/{ident}/snapshot"
            self.assertEqual((await client.get(path)).status_code, 503)
            activate(caps, "b", RGB)
            red = atlas.channels["a", RGB][0]
            red.callback(image([255, 0, 0]))
            atlas.channels["b", RGB][0].callback(image([0, 0, 255]))
            caps.refresh()
            self.assertEqual(len(atlas.channels["a", RGB]), 1)
            for color, id in enumerate(["a", "b"]):
                result = await client.get(f"/api/v1/sources/{instance_id(id, RGB)}/snapshot")
                pixel = Image.open(io.BytesIO(result.content)).getpixel((0, 0))
                self.assertEqual(pixel.index(max(pixel)), color * 2)
            entry = caps.source(ident)
            entry.raw_sample = entry.raw_sample._replace(received_at=entry.raw_sample.received_at - 9)
            entry.view.sample = entry.view.sample._replace(received_at=entry.view.sample.received_at - 9)
            source = next(source for source in caps.catalog()["sources"] if source["id"] == ident)
            self.assertEqual(source["status"], "ready")
            self.assertGreaterEqual(source["sample_age_s"], 9)
            self.assertNotIn("sample_ttl_s", source)
            retained = await client.get(path)
            self.assertEqual(retained.status_code, 200)
            pixel = Image.open(io.BytesIO(retained.content)).getpixel((0, 0))
            self.assertEqual(pixel.index(max(pixel)), 0)
            atlas.providers = [replace(a, registration_id="second"), chassis, atlas.providers[-1]]
            caps.refresh()
            self.assertTrue(red.closed)
            self.assertEqual((await client.get(path)).status_code, 503)
            self.assertEqual((await client.get(f"/api/v1/sources/{instance_id('b', RGB)}/snapshot")).status_code, 404)
            atlas.channels["a", RGB][-1].callback(image([255, 0, 0]))
            self.assertEqual((await client.get(path)).status_code, 200)
            command_path = f"/api/v1/controllers/{instance_id('chassis', TWIST)}/command"
            activate(caps, "chassis", TWIST)
            commands = atlas.channels["chassis", TWIST][0].commands
            for invalid in ['0.3', '"0.1"', 'true', 'NaN', 'Infinity']:
                result = await client.post(command_path, content=f'{{"linear_x":{invalid},"angular_z":0}}',
                                           headers={"content-type": "application/json"})
                self.assertEqual(result.status_code, 422, result.text)
            self.assertEqual(commands, [])
            self.assertEqual((await client.post(command_path, json={"linear_x": 0.2, "angular_z": 0.4})).status_code, 204)
            self.assertEqual(commands[-1], {"linear": {"x": 0.2, "y": 0.0}, "angular": {"z": 0.4}})
            defaulted_id = instance_id("defaulted", TWIST)
            defaulted = f"/api/v1/controllers/{defaulted_id}/command"
            entry = next(item for item in caps.catalog()["controllers"] if item["id"] == defaulted_id)
            self.assertNotIn("limits", entry)
            command = await client.post(defaulted, json={"linear_x": 0.3, "angular_z": 0.7})
            self.assertEqual(command.status_code, 403)
            self.assertNotIn(("defaulted", TWIST), atlas.channels)
            configured = await client.post(command_path, json={"linear_x": 0.3, "angular_z": 0})
            self.assertEqual(configured.status_code, 422)
            unavailable_axis = await client.post(defaulted, json={"linear_x": 0, "linear_y": 0.1, "angular_z": 0})
            self.assertEqual(unavailable_axis.status_code, 403)
            atlas.failed = True
            caps.refresh()
            self.assertFalse((await client.get("/api/v1/catalog")).json()["discovery_ok"])
            self.assertEqual((await client.post(command_path, json={"linear_x": 0.2, "angular_z": 0})).status_code, 503)
            self.assertEqual((await client.post(command_path, json={"linear_x": 0, "angular_z": 0})).status_code, 204)
            atlas.failed = False
            atlas.providers = []
            caps.refresh()
            self.assertEqual(caps.catalog(),
                             {"catalog_version": 2, "discovery_ok": True,
                              "sources_ws_path": "/api/v1/sources/ws",
                              "stream_limits": {"fps_default": 10, "fps_max": 30,
                                                "quality_default": 80, "quality_max": 95},
                              "sources": [], "controllers": [],
                              "queries": [],
                              "streams": []})


    async def test_shutdown_stops_only_motion_requested_by_gateway(self):
        atlas = FakeAtlas()
        limits = {"linear_x_max_mps": 0.25, "linear_y_max_mps": 0, "angular_z_max_rad_s": 0.5}
        config = GatewayConfig(controllers={"moving": limits, "stopped": limits, "idle": limits})
        atlas.providers = [provider(name, TWIST) for name in config.controllers]
        caps = Capabilities(atlas, "test", config)
        caps.refresh()
        for name in ("moving", "stopped"):
            caps.publish(instance_id(name, TWIST), 0.2, 0.0, owner="test")
        zero = {"linear": {"x": 0.0, "y": 0.0}, "angular": {"z": 0.0}}
        caps.publish(instance_id("stopped", TWIST), 0.0, 0.0, owner="test")
        caps.close()
        moving, stopped = (atlas.channels[name, TWIST][0]
                           for name in ("moving", "stopped"))
        self.assertEqual(moving.commands, [{"linear": {"x": 0.2, "y": 0.0}, "angular": {"z": 0.0}}, zero])
        self.assertEqual(stopped.commands, moving.commands)
        # Lazy: an untouched controller never gets a channel.
        self.assertNotIn(("idle", TWIST), atlas.channels)
        self.assertTrue(all(channel.closed for channel in (moving, stopped)))

    async def test_manual_views_keep_raw_binary_and_do_not_change_other_readers(self):
        atlas = FakeAtlas()
        contract = "demo/primitive/custom/sample"
        atlas.extra_contracts = [ContractDescriptor(
            contract, "2", mode="topic_out", io_msg_type="demo_msgs/msg/Sample",
            msg_fields=(FieldSpec("frame", "sensor_msgs/msg/Image"),),
        )]
        atlas.providers = [provider("custom", contract)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "custom", contract)
        frame = image([255, 0, 0])
        frame.get_fields_and_field_types = lambda: {"encoding": "string", "data": "uint8[]"}
        atlas.channels["custom", contract][0].callback(SimpleNamespace(frame=frame))
        ident = instance_id("custom", contract)
        path = f"/api/v1/sources/{ident}/snapshot"
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(config, caps)),
                                     base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            before = (await client.get(path)).json()
            params = {"kind": "rgb", "mapping": '{"$":"frame"}'}
            response = await client.get(path, params=params)
            self.assertEqual(response.status_code, 200, response.text)
            self.assertEqual(response.headers["content-type"], "image/jpeg")
            self.assertEqual(Image.open(io.BytesIO(response.content)).size, (4, 4))
            self.assertEqual((await client.get(path)).json(), before)
            self.assertEqual(caps.source(ident).binding.kind, "fields")
            self.assertEqual(len(atlas.channels["custom", contract]), 1)
            bad = await client.get(path, params={"kind": "pointcloud"})
            self.assertEqual(bad.status_code, 422)
            self.assertIn("Cannot render", bad.json()["detail"])
            scalar = await client.get(path, params={"kind": "pointcloud", "mapping": '{"data":"frame.width"}'})
            self.assertEqual(scalar.status_code, 422)
            self.assertIn("not a scalar", scalar.json()["detail"])
            # Check dimensions before a renderer allocates image-sized buffers.
            frame.width = 100_000_000
            oversized = await client.get(path, params=params | {"mapping": '{"$":"frame","height":"frame.width"}'})
            self.assertEqual(oversized.status_code, 422)
            self.assertIn("dimensions", oversized.json()["detail"])
            encoded = io.BytesIO()
            Image.new("RGB", (1, 1)).save(encoded, format="PNG")
            old_data = frame.data
            frame.data, frame.format = encoded.getvalue(), "png"
            with patch("client_gateway.rendering.Image.frombytes", side_effect=AssertionError("Image allocation before validation")):
                mixed = await client.get(path, params={"kind":"depth", "mapping":'{"$":"frame"}'})
            self.assertEqual(mixed.status_code, 422)
            self.assertIn("dimensions", mixed.json()["detail"])
            frame.data, frame.width = old_data, 4
            del frame.format
            for mapping in ('[]', '{"data":"__class__"}', '{"$":"frame.__dict__"}'):
                self.assertEqual((await client.get(path, params={"kind": "fields", "mapping": mapping})).status_code, 422)
            self.assertEqual((await client.get(path, params={"kind": "move"})).status_code, 422)
            self.assertEqual((await client.get(path, params={"kind": "fields", "mapping": "x" * 4097})).status_code, 422)

    async def test_mapped_scan_binary_retains_the_last_sample(self):
        atlas = FakeAtlas()
        contract = "demo/primitive/custom/scan"
        atlas.extra_contracts = [ContractDescriptor(contract, "1", mode="topic_out",
            io_msg_type="demo_msgs/msg/Scan", msg_fields=(FieldSpec("distances", "float32", is_array=True),))]
        atlas.providers = [provider("custom", contract)]
        config = GatewayConfig()
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "custom", contract)
        atlas.channels["custom", contract][0].callback(SimpleNamespace(
            distances=list(range(100)), angle_min=0, angle_max=1, angle_increment=.01,
            range_min=0, range_max=100))
        ident = instance_id("custom", contract)
        params = {"kind": "scan2d", "mapping": '{"ranges":"distances"}'}
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(config, caps)),
                                     base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            base = f"/api/v1/sources/{ident}"
            layout = (await client.get(base + "/snapshot", params=params)).json()
            self.assertEqual(layout["binary_layout"]["ranges_count"], 100)
            payload = await client.get(base + "/binary", params=params)
            self.assertEqual(payload.content, struct.pack("<100f", *range(100)))
            followed = await client.get(layout["binary_path"])
            self.assertEqual(followed.status_code, 200)
            self.assertEqual(followed.content, payload.content)
            for mapping in ('{"ranges":"does_not_exist"}', '{"ranges":"distances","intensities":"missing"}'):
                invalid = await client.get(base + "/snapshot", params={"kind":"scan2d", "mapping":mapping})
                self.assertEqual(invalid.status_code, 422)
                self.assertIn("does not exist", invalid.json()["detail"])
            default = (await client.get(base + "/snapshot")).json()
            self.assertTrue(default["truncated"])
            entry = caps.source(ident)
            entry.raw_sample = entry.raw_sample._replace(received_at=entry.raw_sample.received_at - 9)
            retained = await client.get(base + "/binary", params=params)
            self.assertEqual(retained.status_code, 200)
            self.assertEqual(retained.content, payload.content)
            self.assertEqual(retained.headers["x-gateway-sequence"], payload.headers["x-gateway-sequence"])
            unchanged = await client.get(base + "/binary", params=params, headers={"If-None-Match": payload.headers["etag"]})
            self.assertEqual(unchanged.status_code, 304)

    async def test_custom_contracts_use_message_type_and_publish_read_only_fields(self):
        atlas = FakeAtlas()
        camera = "demo/primitive/wrist/rgb"
        odom = "demo/primitive/base/pose"
        telemetry = "demo/primitive/motor/telemetry"
        missing = "demo/primitive/motor/missing"
        input_id = "demo/primitive/motor/velocity"
        rpc_id = "demo/primitive/motor/reset"
        atlas.extra_contracts = [
            ContractDescriptor(camera, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/Image"),
            ContractDescriptor(odom, "1", mode="topic_out", io_msg_type="nav_msgs/msg/Odometry"),
            ContractDescriptor(telemetry, "2", mode="topic_out", io_msg_type="demo_msgs/msg/Telemetry",
                               msg_fields=(FieldSpec("motor", "demo_msgs/Motor"), FieldSpec("load", "float32"),
                                           FieldSpec("history", "int32", is_array=True), FieldSpec("serial", "uint64"))),
            ContractDescriptor(missing, "1", mode="topic_out", io_msg_type="missing_msgs/msg/Missing"),
            ContractDescriptor(input_id, "1", mode="topic_in", io_msg_type="geometry_msgs/msg/Twist"),
            ContractDescriptor(rpc_id, "1", mode="rpc"),
        ]
        atlas.missing_types.add(missing)
        atlas.providers = [provider("test_body", camera, odom, telemetry, missing, input_id, rpc_id)]
        config = GatewayConfig(controllers={"test_body": {
            "linear_x_max_mps": 0.25, "linear_y_max_mps": 0, "angular_z_max_rad_s": 0.5}},
            field_display={telemetry: {"motor.temperature": {
                "label": "Motor", "unit": "°C", "chart": "line"}}})
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        activate(caps, "test_body", camera, telemetry)
        atlas.channels["test_body", camera][0].callback(image([255, 0, 0]))
        channel = atlas.channels["test_body", telemetry][0]
        channel.callback(SimpleNamespace(
            motor=SimpleNamespace(temperature=42.5, get_fields_and_field_types=lambda: {"temperature": "double"}),
            load=float("nan"), history=array("i", range(20)), serial=2**63 + 1,
        ))
        caps.refresh()
        self.assertEqual(len(atlas.channels["test_body", telemetry]), 1)
        app = create_app(config, caps)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
            result = (await client.get("/api/v1/catalog")).json()
            sources = {entry["contract_id"]: entry for entry in result["sources"]}
            self.assertEqual(set(sources), {camera, odom, telemetry, missing})
            self.assertEqual(result["controllers"], [])
            self.assertEqual(sources[camera]["kind"], "rgb")
            self.assertEqual(sources[odom]["kind"], "odometry")
            self.assertEqual(sources[missing]["status"], "idle")
            self.assertEqual((await client.get(sources[missing]["snapshot_path"])).status_code, 503)
            probed = {entry["contract_id"]: entry for entry in
                      (await client.get("/api/v1/catalog")).json()["sources"]}[missing]
            self.assertEqual(probed["status"], "unavailable")
            self.assertEqual(probed["reason"], "ROS 2 message type is unavailable")
            source = sources[telemetry]
            self.assertEqual(source["field_display"]["motor.temperature"],
                             {"label": "Motor", "unit": "°C", "chart": "line"})
            self.assertNotIn("stream_path", source)
            data = (await client.get(source["snapshot_path"])).json()
            self.assertEqual(data, {"fields": {
                "motor.temperature": 42.5, "load": None, "serial": str(2**63 + 1),
                **{f"history[{i}]": i for i in range(8)},
            }, "truncated": True})
            entry = caps.source(source["id"])
            entry.view.sample = entry.view.sample._replace(received_at=entry.view.sample.received_at - 9)
            self.assertEqual(entry.status(True), "ready")
            self.assertEqual((await client.get(source["snapshot_path"])).json(), data)

    async def test_twist_and_input_ready_initially_custom_move_steps_and_max_streams(self):
        atlas = FakeAtlas()
        move_id = "robonix/primitive/chassis/move"
        input_id = "demo/primitive/motor/input"
        camera2 = "demo/primitive/wrist/rgb"
        atlas.extra_contracts = [
            ContractDescriptor(move_id, "1", mode="rpc", io_srv_type="chassis/srv/ExecuteMoveCommand"),
            ContractDescriptor(input_id, "1", mode="topic_in", io_msg_type="std_msgs/msg/String"),
            ContractDescriptor(camera2, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/Image"),
        ]
        atlas.providers = [
            provider("base", TWIST, RGB, camera2, input_id),
            CapabilityProvider(
                "chassis", Kind.PRIMITIVE, "test", state=LifecycleState.ACTIVE, registration_id="first",
                capabilities=(Capability("chassis", Kind.PRIMITIVE, move_id, Transport.GRPC),),
            ),
        ]

        class GrpcChannel(FakeChannel):
            def __init__(self):
                super().__init__()
                self.calls = []

            def call(self, request, *, timeout):
                self.calls.append((request, timeout))
                return SimpleNamespace(status=SimpleNamespace(data='{"status":"done"}'))

        grpc_channel = GrpcChannel()
        orig_connect = atlas.connect_channel
        atlas.connect_channel = lambda **kwargs: (
            grpc_channel if kwargs["contract_id"] == move_id else orig_connect(**kwargs)
        )
        config = GatewayConfig(
            controllers={"base": {"linear_x_max_mps": 0.5, "linear_y_max_mps": 0, "angular_z_max_rad_s": 1.0}},
            move_limits={"chassis": {"forward_m": 0.2, "rotate_deg": 30.0}},
            action_timeout_s=7.5,
            max_streams=1,
        )
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        catalog = caps.catalog()
        controllers = {entry["kind"]: entry for entry in catalog["controllers"]}
        self.assertEqual(controllers["twist"]["status"], "ready")
        self.assertEqual(controllers["move"]["steps"], {"forward_m": 0.2, "rotate_deg": 30.0})
        self.assertNotIn("inputs", catalog)

        caps.move(controllers["move"]["id"], 0.2, 0, owner="test")
        self.assertEqual(grpc_channel.calls[0][1], 7.5)

        sources = {entry["contract_id"]: entry for entry in catalog["sources"]}
        activate(caps, "base", RGB)
        atlas.channels["base", RGB][0].callback(image([0, 255, 0]))
        app = create_app(config, caps)

        # Hold one active ASGI stream open so max_streams=1 is saturated concurrently.
        import asyncio
        first_chunk = asyncio.Event()
        stop_stream = asyncio.Event()
        stream_statuses = []

        async def receive1():
            await stop_stream.wait()
            return {"type": "http.disconnect"}

        async def send1(message):
            if message["type"] == "http.response.start":
                stream_statuses.append(message["status"])
            elif message["type"] == "http.response.body" and message.get("body"):
                first_chunk.set()

        scope1 = {
            "type": "http", "asgi": {"version": "3.0"}, "http_version": "1.1",
            "method": "GET", "path": sources[RGB]["stream_path"],
            "raw_path": sources[RGB]["stream_path"].encode(), "query_string": b"", "headers": [],
        }
        stream_task = asyncio.create_task(app(scope1, receive1, send1))
        try:
            await asyncio.wait_for(first_chunk.wait(), timeout=2.0)
            self.assertEqual(stream_statuses, [200])
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url="http://gateway", headers={"X-Robonix-Control-ID":"test"}) as client:
                rejected = await client.get(sources[camera2]["stream_path"])
                self.assertEqual(rejected.status_code, 503)
                self.assertEqual(rejected.json()["detail"], "Camera stream capacity reached")
                self.assertEqual(atlas.channels.get(("base", camera2), []), [])
        finally:
            stop_stream.set()
            stream_task.cancel()
            try:
                await stream_task
            except asyncio.CancelledError:
                pass

    def test_controller_websocket_commands_and_disconnect_stop(self):
        from starlette.testclient import TestClient
        from starlette.websockets import WebSocketDisconnect

        atlas = FakeAtlas()
        config = GatewayConfig(controllers={"chassis": {
            "linear_x_max_mps": 0.25, "linear_y_max_mps": 0, "angular_z_max_rad_s": 0.5}})
        atlas.providers = [provider("chassis", TWIST)]
        caps = Capabilities(atlas, "test", config)
        self.addCleanup(caps.close)
        caps.refresh()
        ctrl = caps.catalog()["controllers"][0]
        self.assertEqual(ctrl["command_ws_path"], f"/api/v1/controllers/{ctrl['id']}/ws")

        app = create_app(config, caps)
        with TestClient(app) as client:
            with self.assertRaises(WebSocketDisconnect):
                with client.websocket_connect(ctrl["command_ws_path"], headers={"Origin": "http://evil"}):
                    pass

            with client.websocket_connect(
                ctrl["command_ws_path"],
                headers={"X-Robonix-Control-ID": "ws-driver", "X-Robonix-Registration-ID": ctrl["registration_id"]},
            ) as ws:
                ws.send_json({"linear_x": 0.2, "angular_z": 0.1})
                # Out-of-bounds command returns structured error without breaking session.
                ws.send_json({"linear_x": 0.9, "angular_z": 0.0})
                err = ws.receive_json()
                self.assertEqual(err["type"], "error")
                self.assertEqual(err["status"], 422)

        commands = atlas.channels["chassis", TWIST][0].commands
        self.assertEqual(commands[0], {"linear": {"x": 0.2, "y": 0.0}, "angular": {"z": 0.1}})
        # Closing the WebSocket while moving immediately publishes zero velocity.
        self.assertEqual(commands[-1], {"linear": {"x": 0.0, "y": 0.0}, "angular": {"z": 0.0}})

    def test_multiplexed_sources_websocket_streams_camera_binary_and_telemetry(self):
        import json
        import struct
        import time
        from starlette.testclient import TestClient
        from starlette.websockets import WebSocketDisconnect

        atlas = FakeAtlas()
        scan_contract = "robonix/primitive/lidar/lidar"
        atlas.extra_contracts = [ContractDescriptor(scan_contract, "1", mode="topic_out", io_msg_type="sensor_msgs/msg/LaserScan")]
        atlas.providers = [provider("cam", RGB), provider("lidar", scan_contract), provider("chassis", ODOM)]
        caps = Capabilities(atlas, "test", GatewayConfig())
        self.addCleanup(caps.close)
        caps.refresh()
        catalog = caps.catalog()
        self.assertEqual(catalog["sources_ws_path"], "/api/v1/sources/ws")

        cam_id = instance_id("cam", RGB)
        scan_id = instance_id("lidar", scan_contract)
        odom_id = instance_id("chassis", ODOM)

        app = create_app(caps.config, caps)
        with TestClient(app) as client:
            with self.assertRaises(WebSocketDisconnect):
                with client.websocket_connect("/api/v1/sources/ws", headers={"Origin": "http://evil"}):
                    pass

            with client.websocket_connect("/api/v1/sources/ws") as ws:
                ws.send_json({"op": "subscribe", "id": cam_id, "fps": 15, "quality": 80})
                ws.send_json({"op": "subscribe", "id": scan_id})
                ws.send_json({"op": "subscribe", "id": odom_id})

                deadline = time.monotonic() + 2.0
                while not all(key in atlas.channels for key in (("cam", RGB), ("lidar", scan_contract), ("chassis", ODOM))):
                    assert time.monotonic() < deadline
                    time.sleep(0.01)

                atlas.channels["cam", RGB][0].callback(image([255, 0, 0]))
                atlas.channels["lidar", scan_contract][0].callback(SimpleNamespace(
                    ranges=[1.2, 2.4], intensities=[], angle_min=0.0, angle_max=1.0,
                    angle_increment=0.5, range_min=0.1, range_max=10.0,
                ))
                atlas.channels["chassis", ODOM][0].callback(SimpleNamespace(
                    header=SimpleNamespace(frame_id="odom", stamp=SimpleNamespace(sec=1, nanosec=0)),
                    child_frame_id="base_link",
                    pose=SimpleNamespace(pose=SimpleNamespace(
                        position=SimpleNamespace(x=1.5, y=-0.5, z=0.0),
                        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                    )),
                    twist=SimpleNamespace(twist=SimpleNamespace(
                        linear=SimpleNamespace(x=0.2, y=0.0, z=0.0),
                        angular=SimpleNamespace(x=0.0, y=0.0, z=0.1),
                    )),
                ))

                received_binary = {}
                received_json = {}
                for _ in range(3):
                    msg = ws.receive()
                    if msg.get("bytes") is not None:
                        raw = msg["bytes"]
                        hdr_len = struct.unpack(">I", raw[:4])[0]
                        hdr = json.loads(raw[4:4 + hdr_len].decode("utf-8"))
                        received_binary[hdr["id"]] = (hdr, raw[4 + hdr_len:])
                        ws.send_json({"op": "ack", "id": hdr["id"], "seq": hdr["seq"]})
                    elif msg.get("text") is not None:
                        data = json.loads(msg["text"])
                        received_json[data["id"]] = data

                self.assertEqual(received_binary[cam_id][0]["mime"], "image/jpeg")
                self.assertTrue(received_binary[cam_id][1].startswith(b"\xff\xd8"))
                self.assertEqual(received_binary[scan_id][0]["kind"], "scan2d")
                self.assertEqual(received_binary[scan_id][0]["layout"]["ranges_count"], 2)
                self.assertEqual(received_json[odom_id]["op"], "sample")
                self.assertEqual(received_json[odom_id]["data"]["position"]["x"], 1.5)

                # Unsubscribe stops forwarding for that source.
                ws.send_json({"op": "unsubscribe", "id": odom_id})
                ws.send_json({"op": "subscribe", "id": "missing"})
                err = ws.receive_json()
                self.assertEqual(err["op"], "error")
                self.assertEqual(err["status"], 404)
