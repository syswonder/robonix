# SPDX-License-Identifier: MulanPSL-2.0
"""Unit tests for the Forge Mod provider protocol, ROS adapters, and actions."""
from __future__ import annotations

import base64
import json
import math
import os
import socket
import struct
import sys
import threading
import unittest
from io import BytesIO
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10 on Humble and JetPack 6 hosts
    import tomli as tomllib

from PIL import Image as PILImage
import yaml

import minecraft_mod_driver.driver as driver
from minecraft_mod_driver.driver import (
    MinecraftModClient,
    cmd_vel_level_pitch_delta_deg,
    cmd_vel_message_values,
    cmd_vel_payload,
    camera_quaternion_from_pitch,
    configured_bool,
    configured_cmd_vel_bridge,
    configured_eye_height,
    configured_frequency,
    configured_lidar_range,
    configured_lidar_ray_count,
    configured_lidar_rings,
    configured_route_inspection,
    configured_search_area,
    configured_use_sim_time,
    depth_view_to_image,
    execute_move_command,
    lidar_ring_entries,
    lidar_scan_values,
    observation_pose,
    observation_timestamp,
    quaternion_from_yaw_pitch,
    rendered_view_to_rgb_image,
    rendered_view_to_image,
    semantic_objects_payload,
)


def semantic_target(x: int = 2, y: int = 64, z: int = 1) -> str:
    """Register one stable semantic ID as the primitive's native target."""
    object_id = f"test:dimension@{x},{y},{z}"
    with driver.semantic_blocks_lock:
        driver.semantic_block_positions[object_id] = (x, y, z)
    return object_id


def semantic_entity_target(
    entity_uuid: str = "12345678-1234-5678-1234-567812345678",
    label: str = "minecraft:zombie",
) -> str:
    """Register one stable Scene identity as a live native entity target."""
    object_id = f"{driver.minecraft_mod.id}/entity:test@{entity_uuid}"
    with driver.semantic_blocks_lock:
        driver.semantic_entity_targets[object_id] = (entity_uuid, label)
    return object_id


def _search_result(**overrides) -> dict:
    """Build one protocol-valid Mod area-search result."""
    result = {
        "found": True,
        "dimension": "minecraft:overworld",
        "candidate_blocks": 100,
        "scanned_blocks": 100,
        "skipped_unloaded_chunks": 0,
        "truncated": False,
        "timed_out": False,
        "detail": "found 1 line-of-sight visible target block",
        "matches": [{
            "label": "minecraft:chest",
            "x": 4,
            "y": 64,
            "z": -7,
            "distance_m": 3.5,
            "registered": True,
        }],
    }
    result.update(overrides)
    return result


class MinecraftModClientTest(unittest.TestCase):
    """Exercises the provider side without launching Minecraft."""

    def setUp(self) -> None:
        """Snapshot mutable driver globals so tests never leak state."""
        self._saved_state = (
            dict(driver.semantic_block_positions),
            dict(driver.semantic_entity_targets),
            dict(driver.route_path_inspections),
            driver.previous_odom_sample,
            driver.latest_observed_pitch_rad,
            driver.odom_relative_origin,
            driver.odom_linear_drift_rate,
            driver.odom_yaw_drift_rad_per_m,
            driver.odom_drift_seed,
            driver._odom_prev_world,
            driver._odom_integrated,
            driver._odom_rng,
            driver.cmd_vel_auto_level_pitch,
            driver.auto_step_jump,
            driver.latest_cmd_vel,
            driver.use_sim_time,
            driver.clock_publisher,
            driver.lidar_publisher,
            driver.lidar_rings_publisher,
            driver.lidar_low_publisher,
            driver.lidar_high_publisher,
            driver.lidar_rings,
            driver.lidar_ray_count,
            driver.lidar_range_max,
            driver.lidar_frame_id,
            driver.lidar_stream_hz,
            driver.rtk_fix_publisher,
            driver.rtk_status_publisher,
            driver.rtk_enabled,
            driver.rtk_topic,
            driver.rtk_status_topic,
            driver.rtk_frame_id,
            driver.rtk_stream_hz,
            driver.rtk_max_range_m,
            driver.rtk_noise_enabled,
            dict(driver.last_stream_errors),
        )
        with driver.semantic_blocks_lock:
            driver.semantic_block_positions.clear()
            driver.semantic_entity_targets.clear()
        with driver.route_obstacles_lock:
            driver.route_path_inspections.clear()
        driver.odom_relative_origin = False
        driver.odom_linear_drift_rate = 0.0
        driver.odom_yaw_drift_rad_per_m = 0.0
        driver.odom_drift_seed = 42
        driver._odom_prev_world = None
        driver._odom_integrated = None
        driver._odom_rng = None
        driver.cmd_vel_auto_level_pitch = True
        driver.auto_step_jump = True
        driver.use_sim_time = False
        driver.clock_publisher = None
        driver.lidar_rings = ()
        driver.rtk_fix_publisher = None
        driver.rtk_status_publisher = None
        driver.rtk_enabled = False
        driver.rtk_frame_id = "minecraft_rtk"

    def tearDown(self) -> None:
        """Restore mutable driver globals after every test."""
        (
            blocks,
            entities,
            inspections,
            driver.previous_odom_sample,
            driver.latest_observed_pitch_rad,
            driver.odom_relative_origin,
            driver.odom_linear_drift_rate,
            driver.odom_yaw_drift_rad_per_m,
            driver.odom_drift_seed,
            driver._odom_prev_world,
            driver._odom_integrated,
            driver._odom_rng,
            driver.cmd_vel_auto_level_pitch,
            driver.auto_step_jump,
            driver.latest_cmd_vel,
            driver.use_sim_time,
            driver.clock_publisher,
            driver.lidar_publisher,
            driver.lidar_rings_publisher,
            driver.lidar_low_publisher,
            driver.lidar_high_publisher,
            driver.lidar_rings,
            driver.lidar_ray_count,
            driver.lidar_range_max,
            driver.lidar_frame_id,
            driver.lidar_stream_hz,
            driver.rtk_fix_publisher,
            driver.rtk_status_publisher,
            driver.rtk_enabled,
            driver.rtk_topic,
            driver.rtk_status_topic,
            driver.rtk_frame_id,
            driver.rtk_stream_hz,
            driver.rtk_max_range_m,
            driver.rtk_noise_enabled,
            stream_errors,
        ) = self._saved_state
        with driver.semantic_blocks_lock:
            driver.semantic_block_positions.clear()
            driver.semantic_block_positions.update(blocks)
            driver.semantic_entity_targets.clear()
            driver.semantic_entity_targets.update(entities)
        with driver.route_obstacles_lock:
            driver.route_path_inspections.clear()
            driver.route_path_inspections.update(inspections)
        with driver.stream_error_lock:
            driver.last_stream_errors.clear()
            driver.last_stream_errors.update(stream_errors)

    def test_one_provider_owns_all_colocated_contracts(self) -> None:
        """Keep one deploy instance, provider identity, and lifecycle owner."""
        self.assertEqual(driver.minecraft_camera.namespace, "robonix/primitive/camera")
        self.assertIs(driver.minecraft_camera, driver.minecraft_mod)
        self.assertIs(driver.minecraft_chassis, driver.minecraft_mod)
        self.assertIs(driver.minecraft_perception, driver.minecraft_mod)
        self.assertIs(driver.minecraft_lidar, driver.minecraft_mod)
        self.assertIs(driver.minecraft_actions, driver.minecraft_mod)

    def test_manifest_declares_twist_in_and_explicit_transports(self) -> None:
        """Declare twist_in, explicit transports, and PR 1 version alignment."""
        pkg_root = Path(__file__).resolve().parents[1]
        manifest = yaml.safe_load((pkg_root / "package_manifest.yaml").read_text(encoding="utf-8"))
        self.assertEqual(manifest["package"]["version"], "0.2.0")
        capabilities = manifest["capabilities"]
        names = {capability["name"] for capability in capabilities}
        for capability in capabilities:
            self.assertTrue(
                capability.get("transport"),
                f"missing transport on {capability['name']}",
            )
            self.assertFalse(
                capability["name"].endswith("/driver"),
                f"unexpected legacy driver contract {capability['name']}",
            )
        twist_in = next(
            capability
            for capability in capabilities
            if capability["name"] == "robonix/primitive/chassis/twist_in"
        )
        self.assertEqual(twist_in["transport"], "ros2")
        lidar_cap = next(
            capability
            for capability in capabilities
            if capability["name"] == "robonix/primitive/lidar/lidar"
        )
        self.assertEqual(lidar_cap["transport"], "ros2")
        self.assertIn("robonix/primitive/camera/intrinsics", names)
        self.assertIn("robonix/primitive/minecraft/deposit_item", names)

    def test_capabilities_have_unique_ids_and_no_orphans(self) -> None:
        """Prevent duplicate [contract] ids (Atlas overwrite bug), Chronos leaks, and orphaned files."""
        pkg_root = Path(__file__).resolve().parents[1]
        manifest_paths = {}
        for manifest_name in ("package_manifest.yaml", "package_manifest.outdoor.yaml"):
            manifest = yaml.safe_load((pkg_root / manifest_name).read_text(encoding="utf-8"))
            self.assertEqual(manifest["package"]["version"], "0.2.0", manifest_name)
            for capability in manifest["capabilities"]:
                name = capability["name"]
                self.assertTrue(capability.get("transport"), f"missing transport on {name}")
                self.assertFalse(name.endswith("/driver"), f"unexpected legacy driver contract {name}")
                self.assertFalse(name.startswith("robonix/primitive/clock/"), f"unexpected Chronos contract {name}")
                rel = capability.get("path")
                if rel:
                    self.assertTrue((pkg_root / rel).is_file(), f"missing manifest path in {manifest_name}: {rel}")
                    self.assertEqual(manifest_paths.setdefault(rel, name), name)

        seen_ids: dict[str, str] = {}
        referenced_idls: set[str] = set()
        for toml_path in sorted((pkg_root / "capabilities").rglob("*.toml")):
            rel = toml_path.relative_to(pkg_root).as_posix()
            self.assertIn(rel, manifest_paths, f"unreferenced contract TOML: {rel}")
            with toml_path.open("rb") as stream:
                contract = tomllib.load(stream)["contract"]
            cid = contract["id"]
            self.assertEqual(cid, manifest_paths[rel], rel)
            self.assertNotIn(
                cid,
                seen_ids,
                f"duplicate contract id {cid!r}: {seen_ids.get(cid)} vs {rel}",
            )
            seen_ids[cid] = rel
            idl = str(contract.get("idl", ""))
            if idl.startswith("minecraft/"):
                referenced_idls.add(f"capabilities/lib/{idl}")

        for idl_path in sorted((pkg_root / "capabilities" / "lib" / "minecraft" / "srv").glob("*.srv")):
            rel = idl_path.relative_to(pkg_root).as_posix()
            self.assertIn(rel, referenced_idls, f"orphaned .srv file: {rel}")

    def test_outdoor_contracts_use_shared_cloud_and_simulator_status(self) -> None:
        """The simulator JSON must never shadow the shared GnssStatus contract."""
        root = Path(__file__).resolve().parents[1]
        manifest = yaml.safe_load((root / "package_manifest.outdoor.yaml").read_text())
        entries = {entry["name"]: entry for entry in manifest["capabilities"]}
        self.assertNotIn("path", entries["robonix/primitive/lidar/lidar3d"])
        self.assertNotIn("robonix/primitive/gnss/rtk_status", entries)
        status = entries["robonix/primitive/minecraft/rtk_status"]
        contract = tomllib.loads((root / status["path"]).read_text())["contract"]
        self.assertEqual(contract["idl"], "common_interfaces/std_msgs/msg/String.msg")

    def test_aggregate_provider_uses_implicit_shared_lifecycle_contract(self) -> None:
        """Keep callbacks on one provider and let the runtime select shared Driver."""
        provider = driver.minecraft_mod
        self.assertIs(provider._on_init, driver.init_camera)
        self.assertIs(provider._on_activate, driver.activate_camera)
        self.assertIs(provider._on_deactivate, driver.deactivate_camera)
        self.assertIs(provider._on_shutdown, driver.shutdown_camera)

        manifest_path = Path(__file__).resolve().parents[1] / "package_manifest.yaml"
        manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
        lifecycle_contracts = [
            capability["name"]
            for capability in manifest["capabilities"]
            if capability["name"].endswith("/driver")
        ]
        self.assertEqual(lifecycle_contracts, [])


    def test_initialize_chassis_declares_twist_in_ros2_topic(self) -> None:
        """Register robonix/primitive/chassis/twist_in with reliable QoS on cmd_vel_topic."""
        fake_twist = type("FakeTwist", (), {})
        fake_pose_stamped = type("FakePoseStamped", (), {})
        fake_odometry = type("FakeOdometry", (), {})
        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.PoseStamped = fake_pose_stamped
        geometry_msgs_msg.Twist = fake_twist
        geometry_msgs.msg = geometry_msgs_msg
        nav_msgs = ModuleType("nav_msgs")
        nav_msgs_msg = ModuleType("nav_msgs.msg")
        nav_msgs_msg.Odometry = fake_odometry
        nav_msgs.msg = nav_msgs_msg
        tf2_ros = ModuleType("tf2_ros")
        tf2_ros.TransformBroadcaster = Mock(return_value=object())

        fake_node = SimpleNamespace(
            create_publisher=Mock(return_value=object()),
            create_subscription=Mock(return_value=object()),
        )
        saved = (
            driver.odom_publisher,
            driver.odom_transform_broadcaster,
            driver.cmd_vel_subscription,
            driver.ground_truth_publisher,
            driver.cmd_vel_topic,
        )
        try:
            driver.odom_publisher = None
            driver.odom_transform_broadcaster = None
            driver.cmd_vel_subscription = None
            driver.ground_truth_publisher = None
            with patch.dict(
                sys.modules,
                {
                    "geometry_msgs": geometry_msgs,
                    "geometry_msgs.msg": geometry_msgs_msg,
                    "nav_msgs": nav_msgs,
                    "nav_msgs.msg": nav_msgs_msg,
                    "tf2_ros": tf2_ros,
                },
            ), patch.object(
                driver, "init_mod", return_value=driver.Ok()
            ), patch.object(
                driver.RosBackend, "get", return_value=SimpleNamespace(node=fake_node)
            ), patch.object(
                driver.minecraft_chassis, "create_publisher", return_value=object()
            ), patch.object(
                driver.minecraft_chassis, "declare_ros2_topic"
            ) as declare_topic:
                result = driver.initialize_chassis({"cmd_vel_topic": "/cmd_vel"})
            self.assertIsInstance(result, driver.Ok)
            fake_node.create_subscription.assert_called_once_with(
                fake_twist,
                "/cmd_vel",
                driver.receive_cmd_vel,
                10,
            )
            declare_topic.assert_called_once_with(
                "robonix/primitive/chassis/twist_in",
                "/cmd_vel",
                qos="reliable",
            )
        finally:
            (
                driver.odom_publisher,
                driver.odom_transform_broadcaster,
                driver.cmd_vel_subscription,
                driver.ground_truth_publisher,
                driver.cmd_vel_topic,
            ) = saved


    def test_deposit_mod_separates_reach_from_crosshair_failure(self) -> None:
        """Keep deposit errors actionable instead of reporting every miss as reach."""
        source_path = (
            Path(__file__).resolve().parents[1]
            / "src"
            / "main"
            / "java"
            / "com"
            / "robonix"
            / "minecraftmod"
            / "MinecraftActions.java"
        )
        source = source_path.read_text(encoding="utf-8")
        validation = source[
            source.index("private static BlockHitResult validateDepositTarget"):
            source.index(
                "private static BlockHitResult validateExpectedTarget",
                source.index("private static BlockHitResult validateDepositTarget"),
            )
        ]
        reach_error = validation.index("target block is outside interaction reach")
        aim_error = validation.index("crosshair is not aimed at target chest")
        self.assertLess(reach_error, aim_error)
        self.assertIn("minecraft.hitResult", validation)

    def test_deposit_mod_accepts_registered_ids_and_preflights_exact_quantity(self) -> None:
        """Keep arbitrary registry IDs, inventory checks, and capacity checks in the Mod."""
        source_path = (
            Path(__file__).resolve().parents[1]
            / "src"
            / "main"
            / "java"
            / "com"
            / "robonix"
            / "minecraftmod"
            / "MinecraftActions.java"
        )
        source = source_path.read_text(encoding="utf-8")
        deposit = source[
            source.index("public CompletableFuture<JsonObject> depositItem"):
            source.index(
                "public CompletableFuture<JsonObject> withdrawItem",
                source.index("public CompletableFuture<JsonObject> depositItem"),
            )
        ]
        tick = source[
            source.index("private void tickDeposit"):
            source.index(
                "private static void pickNextDepositSource",
                source.index("private void tickDeposit"),
            )
        ]
        self.assertIn("item name is not registered", deposit)
        self.assertIn("player main inventory contains only ", deposit)
        self.assertNotIn("item must be minecraft:dirt", deposit)
        self.assertIn("containerCapacity", tick)
        self.assertLess(tick.index("containerCapacity"), tick.index("pickNextDepositSource"))
        self.assertIn("action.requestedCount()", tick)


    def test_cmd_vel_bridge_configuration_is_bounded(self) -> None:
        """Reject ambiguous topics and unsafe command/deadman limits."""
        self.assertEqual(
            configured_cmd_vel_bridge({}),
            ("/cmd_vel", 0.25, 0.5, 1.2, 1.0),
        )
        with self.assertRaisesRegex(ValueError, "fully-qualified"):
            configured_cmd_vel_bridge({"cmd_vel_topic": "cmd_vel"})
        with self.assertRaisesRegex(ValueError, "command duration"):
            configured_cmd_vel_bridge({
                "cmd_vel_command_duration_sec": 0.5,
                "cmd_vel_timeout_sec": 0.25,
            })

    def test_cmd_vel_translates_planar_twist_to_bounded_mod_chunk(self) -> None:
        """Preserve REP-103 forward/left/yaw signs at the Minecraft boundary."""
        vector = lambda x=0.0, y=0.0, z=0.0: SimpleNamespace(x=x, y=y, z=z)
        message = SimpleNamespace(
            linear=vector(x=0.8),
            angular=vector(z=0.4),
        )

        self.assertEqual(cmd_vel_message_values(message), (0.8, 0.0, 0.4))
        payload = cmd_vel_payload(0.8, 0.0, 0.4, 0.25)
        self.assertEqual(payload["cmd"], "move")
        self.assertEqual(payload["duration_ms"], 250)
        self.assertAlmostEqual(payload["yaw_degrees"], math.degrees(0.1))
        self.assertEqual(cmd_vel_payload(0.0, 0.0, 0.0, 0.25), {"cmd": "stop"})
        self.assertAlmostEqual(driver.cmd_vel_level_pitch_delta_deg(math.radians(40.0)), -30.0)
        self.assertAlmostEqual(driver.cmd_vel_level_pitch_delta_deg(math.radians(12.0)), -12.0)
        self.assertAlmostEqual(driver.cmd_vel_level_pitch_delta_deg(math.radians(-10.0)), 10.0)
        self.assertEqual(driver.cmd_vel_level_pitch_delta_deg(math.radians(0.2)), 0.0)
        leveled = cmd_vel_payload(0.5, 0.0, 0.0, 0.25, pitch_degrees=-12.0)
        self.assertAlmostEqual(leveled["pitch_degrees"], -12.0)

    def test_cmd_vel_rejects_nonplanar_or_excessive_motion(self) -> None:
        """Fail closed before unsupported Nav2 motion reaches the Mod."""
        vector = lambda x=0.0, y=0.0, z=0.0: SimpleNamespace(x=x, y=y, z=z)
        with self.assertRaisesRegex(ValueError, "only planar"):
            cmd_vel_message_values(SimpleNamespace(
                linear=vector(z=0.1),
                angular=vector(),
            ))
        with self.assertRaisesRegex(ValueError, "configured limit"):
            cmd_vel_message_values(SimpleNamespace(
                linear=vector(x=driver.cmd_vel_max_linear + 0.1),
                angular=vector(),
            ))


    def test_inventory_maps_all_stable_slots(self) -> None:
        """Translate the exact 36 main slots and offhand slot without mutation."""
        slots = [
            {"slot": slot, "item": "minecraft:air", "count": 0}
            for slot in range(36)
        ]
        slots.append({"slot": 40, "item": "minecraft:dirt", "count": 2})
        with patch.object(
            driver.client,
            "request",
            return_value={"selected_slot": 3, "slots": slots},
        ) as request:
            response = driver.inventory_mcp(driver.minecraft_mcp.Inventory_Request())
        request.assert_called_once_with(
            {"cmd": "inventory"},
            timeout_sec=max(driver.client.timeout, driver.ACTION_REQUEST_TIMEOUT_SEC),
        )
        self.assertEqual(response.selected_slot, 3)
        self.assertEqual((response.slots[-1].slot, response.slots[-1].count), (40, 2))

    def test_inventory_rejects_inconsistent_empty_slot(self) -> None:
        """Reject a Mod response that pairs air with a nonzero count."""
        slots = [
            {"slot": slot, "item": "minecraft:air", "count": int(slot == 0)}
            for slot in range(36)
        ]
        slots.append({"slot": 40, "item": "minecraft:air", "count": 0})
        with patch.object(driver.client, "request", return_value={"selected_slot": 0, "slots": slots}):
            with self.assertRaisesRegex(RuntimeError, "inconsistent"):
                driver.inventory_mcp(driver.minecraft_mcp.Inventory_Request())

    def test_select_inventory_item_verifies_main_hand_selection(self) -> None:
        """Expose the selected glass-bottle stack and whether it moved to hotbar."""
        message = driver.minecraft_mcp.SelectInventoryItem_Request(
            item="minecraft:glass_bottle",
        )
        result = {
            "selected": True,
            "item": "minecraft:glass_bottle",
            "source_slot": 17,
            "selected_slot": 3,
            "selected_count": 4,
            "moved_to_hotbar": True,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.select_inventory_item_mcp(message)
        self.assertTrue(response.selected)
        self.assertEqual(response.item, "minecraft:glass_bottle")
        self.assertEqual((response.source_slot, response.selected_slot), (17, 3))
        self.assertEqual(response.selected_count, 4)
        self.assertTrue(response.moved_to_hotbar)
        request.assert_called_once_with(
            {"cmd": "select_inventory_item", "item": "minecraft:glass_bottle"},
            timeout_sec=max(driver.client.timeout, driver.ACTION_REQUEST_TIMEOUT_SEC),
        )

    def test_select_inventory_item_rejects_inconsistent_mod_response(self) -> None:
        """Do not claim a verified hand selection from contradictory slot metadata."""
        message = driver.minecraft_mcp.SelectInventoryItem_Request(
            item="minecraft:glass_bottle",
        )
        result = {
            "selected": True,
            "item": "minecraft:glass_bottle",
            "source_slot": 17,
            "selected_slot": 3,
            "selected_count": 4,
            "moved_to_hotbar": False,
        }
        with patch.object(driver.client, "request", return_value=result):
            with self.assertRaisesRegex(RuntimeError, "inconsistent hotbar"):
                driver.select_inventory_item_mcp(message)

    def test_select_inventory_item_mod_handles_hotbar_and_main_inventory(self) -> None:
        """Keep absent-item errors explicit and inventory-to-hotbar swaps native."""
        source = (
            Path(__file__).resolve().parents[1]
            / "src/main/java/com/robonix/minecraftmod/MinecraftActions.java"
        ).read_text(encoding="utf-8")
        method = source[
            source.index("public CompletableFuture<JsonObject> selectInventoryItem"):
            source.index("public CompletableFuture<JsonObject> aimAtBlock")
        ]
        self.assertIn("player main inventory contains no ", method)
        self.assertIn("minecraft.gameMode.handlePickItem(sourceSlot)", method)
        self.assertIn("player.getInventory().selected = sourceSlot", method)
        self.assertIn("item name is not registered: ", method)

    def test_get_state_returns_fresh_minecraft_world_pose(self) -> None:
        """Validate and expose a compact dynamic snapshot without mutation."""
        observation = {
            "timestamp": "2026-07-23T04:31:02.315Z",
            "coordinateFrame": "minecraft_world",
            "dimension": "minecraft:overworld",
            "position": {"x": 12.35, "y": 64.0, "z": -7.82},
            "yaw": 1.25,
            "pitch": -0.2,
            "onGround": True,
            "health": 20.0,
            "food": 18,
            "gameMode": "survival",
        }
        with patch.object(driver.client, "request", return_value=observation) as request:
            response = driver.get_state_mcp(driver.minecraft_mcp.GetState_Request())
        request.assert_called_once_with({"cmd": "observe"})
        self.assertEqual((response.block_x, response.block_y, response.block_z), (12, 64, -8))
        self.assertEqual(response.coordinate_frame, "minecraft_world")
        self.assertAlmostEqual(response.yaw_rad, 1.25)
        self.assertEqual(response.navigation_frame, driver.odom_frame_id)
        self.assertAlmostEqual(response.navigation_x, 12.35)
        self.assertAlmostEqual(response.navigation_y, 7.82)
        self.assertAlmostEqual(
            response.navigation_yaw_rad,
            math.atan2(math.sin(1.25 + math.pi / 2.0), math.cos(1.25 + math.pi / 2.0)),
        )

    def test_get_state_rejects_nonfinite_pose(self) -> None:
        """Never expose an unusable live-state block to Pilot."""
        observation = {
            "timestamp": "2026-07-23T04:31:02.315Z",
            "coordinateFrame": "minecraft_world",
            "dimension": "minecraft:overworld",
            "position": {"x": float("nan"), "y": 64.0, "z": -7.82},
            "yaw": 1.25,
            "pitch": -0.2,
            "onGround": True,
            "health": 20.0,
            "food": 18,
            "gameMode": "survival",
        }
        with patch.object(driver.client, "request", return_value=observation):
            with self.assertRaisesRegex(RuntimeError, "non-finite"):
                driver.get_state_mcp(driver.minecraft_mcp.GetState_Request())

    def test_break_block_targets_crosshair_and_verifies_pickup(self) -> None:
        """Request the crosshair target and require verified dirt pickup."""
        request_message = driver.minecraft_mcp.BreakBlock_Request(
            expected_block="minecraft:dirt", collect=True,
        )
        result = {
            "block_broken": True,
            "original_block": "minecraft:dirt",
            "collected_item": "minecraft:dirt",
            "collected_count": 1,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.break_block_mcp(request_message)
        self.assertEqual(response.collected_count, 1)
        self.assertEqual(request.call_args.args[0], {
            "cmd": "break_block",
            "expected_block": "minecraft:dirt",
            "collect": True,
        })


    def test_route_path_retains_only_dirt_targets_behind_handle(self) -> None:
        """Keep path coordinates private and expose non-dirt blockers as a count."""
        message = driver.minecraft_mcp.InspectRoutePath_Request(
            recovery_token="recovery-path",
            navigation_x=[1.0, 2.0],
            navigation_y=[-4.0, -4.0],
        )
        inspected = {
            "found": True,
            "dirt_count": 2,
            "other_count": 1,
            "dirt_blocks": [
                {"block_name": "minecraft:dirt", "x": 1, "y": 64, "z": 4},
                {"block_name": "minecraft:dirt", "x": 2, "y": 65, "z": 4},
            ],
            "other_blocks": [
                {"block_name": "minecraft:stone", "x": 1, "y": 64, "z": 5},
            ],
        }
        with patch.object(driver.client, "request", return_value=inspected) as request:
            inspection = driver.inspect_route_path_mcp(message)
        self.assertTrue(inspection.found)
        self.assertEqual(inspection.dirt_count, 2)
        self.assertEqual(inspection.other_count, 1)
        self.assertNotIn("1,64,4", inspection.detail)
        self.assertEqual(set(message.to_dict()), {
            "recovery_token", "navigation_x", "navigation_y",
        })
        sent = request.call_args.args[0]
        self.assertEqual(sent["cmd"], "inspect_route_path")
        self.assertEqual(sent["navigation_x"], [1.0, 2.0])
        self.assertEqual(sent["half_width"], driver.route_inspection_half_width_m)
        self.assertEqual(sent["sample_spacing"], driver.route_inspection_sample_spacing_m)
        self.assertEqual(sent["max_blocks"], driver.route_inspection_max_blocks)

        clear = driver.minecraft_mcp.ClearRoutePath_Request(
            inspection_handle=inspection.inspection_handle,
        )
        self.assertEqual(clear.to_dict(), {
            "inspection_handle": inspection.inspection_handle,
        })
        with patch.object(
            driver.client,
            "request",
            side_effect=[
                {"aimed": True, "actual_block": "minecraft:dirt"},
                {"block_broken": True, "original_block": "minecraft:dirt"},
                {"aimed": True, "actual_block": "minecraft:dirt"},
                {"block_broken": True, "original_block": "minecraft:dirt"},
            ],
        ):
            cleared = driver.clear_route_path_mcp(clear)
        self.assertTrue(cleared.cleared)
        self.assertEqual(cleared.cleared_count, 2)
        self.assertEqual(cleared.other_count, 1)

    def test_aim_at_block_resolves_stable_object_id_and_verifies_live_hit(self) -> None:
        """Resolve the selected Scene object ID without VLM coordinate arithmetic."""
        message = driver.minecraft_mcp.AimAtBlockV2_Request(
            object_id=semantic_target(9, 0, 7),
            expected_block="minecraft:chest",
        )
        result = {
            "aimed": True,
            "actual_block": "minecraft:chest",
            "hit_face": "north",
            "final_yaw_deg": 35.5,
            "final_pitch_deg": -12.25,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.aim_at_block_mcp(message)
        self.assertTrue(response.aimed)
        self.assertEqual(response.hit_face, "north")
        self.assertEqual(request.call_args.args[0], {
            "cmd": "aim_at_block",
            "x": 9,
            "y": 0,
            "z": 7,
            "expected_block": "minecraft:chest",
        })

    def test_object_id_resolves_native_block_position(self) -> None:
        """Keep the native coordinate lookup entirely inside the primitive."""
        object_id = semantic_target(44, 0, -10)
        self.assertEqual(driver.native_block_pos(object_id), (44, 0, -10))

    def test_object_id_rejects_unknown_and_empty_values(self) -> None:
        """Never infer a BlockPos from unknown or malformed object identity."""
        with self.assertRaisesRegex(ValueError, "unknown or stale"):
            driver.native_block_pos("missing:object")
        with self.assertRaisesRegex(ValueError, "non-empty"):
            driver.native_block_pos("")

    def test_aim_at_block_rejects_unverified_mod_result(self) -> None:
        """Reject mismatched blocks, invalid faces, and impossible final pitch."""
        message = driver.minecraft_mcp.AimAtBlockV2_Request(
            object_id=semantic_target(2, 64, -3),
            expected_block="minecraft:chest",
        )
        valid = {
            "aimed": True,
            "actual_block": "minecraft:chest",
            "hit_face": "north",
            "final_yaw_deg": 35.5,
            "final_pitch_deg": -12.25,
        }
        cases = (
            ({**valid, "actual_block": "minecraft:dirt"}, "crosshair target"),
            ({**valid, "hit_face": "inside"}, "hit face"),
            ({**valid, "final_pitch_deg": 91.0}, "final pitch"),
        )
        for result, error in cases:
            with self.subTest(error=error), patch.object(
                driver.client, "request", return_value=result,
            ):
                with self.assertRaisesRegex(RuntimeError, error):
                    driver.aim_at_block_mcp(message)

    def test_aim_at_block_rejects_unknown_object_id(self) -> None:
        """Do not turn an unknown Scene identity into an arbitrary BlockPos."""
        message = driver.minecraft_mcp.AimAtBlockV2_Request(
            object_id="missing:object",
            expected_block="minecraft:crafting_table",
        )
        with patch.object(driver.client, "request") as request:
            with self.assertRaisesRegex(ValueError, "unknown or stale"):
                driver.aim_at_block_mcp(message)
        request.assert_not_called()

    def test_aim_at_block_rejects_empty_object_id(self) -> None:
        """Require a stable structured-object identity at the boundary."""
        message = driver.minecraft_mcp.AimAtBlockV2_Request(
            object_id="",
            expected_block="minecraft:crafting_table",
        )
        with patch.object(driver.client, "request") as request:
            with self.assertRaisesRegex(ValueError, "non-empty"):
                driver.aim_at_block_mcp(message)
        request.assert_not_called()

    def test_break_block_rejects_unsupported_block_before_request(self) -> None:
        """Reject blocks outside the confirmed dirt and crafting-table set."""
        message = driver.minecraft_mcp.BreakBlock_Request(expected_block="minecraft:stone")
        with patch.object(driver.client, "request") as request:
            with self.assertRaisesRegex(ValueError, "minecraft:crafting_table"):
                driver.break_block_mcp(message)
        request.assert_not_called()

    def test_break_block_verifies_crafting_table_pickup(self) -> None:
        """Accept a crafting table and require the matching collected item."""
        message = driver.minecraft_mcp.BreakBlock_Request(
            expected_block="minecraft:crafting_table", collect=True,
        )
        result = {
            "block_broken": True,
            "original_block": "minecraft:crafting_table",
            "collected_item": "minecraft:crafting_table",
            "collected_count": 1,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.break_block_mcp(message)
        self.assertEqual(response.collected_item, "minecraft:crafting_table")
        self.assertEqual(request.call_args.args[0]["expected_block"], "minecraft:crafting_table")

        result["collected_item"] = "minecraft:dirt"
        with patch.object(driver.client, "request", return_value=result):
            with self.assertRaisesRegex(RuntimeError, "unexpected collected item"):
                driver.break_block_mcp(message)

    def test_attack_entity_resolves_uuid_and_verifies_kill(self) -> None:
        """Keep moving-target coordinates out of the native combat request."""
        object_id = semantic_entity_target()
        message = driver.minecraft_mcp.AttackEntity_Request(
            object_id=object_id,
            expected_entity="minecraft:zombie",
        )
        result = {
            "killed": True,
            "actual_entity": "minecraft:zombie",
            "attacks_attempted": 4,
            "attacks_landed": 3,
            "bot_health_before": 20.0,
            "bot_health_after": 16.0,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.attack_entity_mcp(message)
        self.assertTrue(response.killed)
        self.assertEqual(response.object_id, object_id)
        self.assertEqual(response.attacks_landed, 3)
        self.assertEqual(request.call_args.args[0], {
            "cmd": "attack_entity",
            "entity_uuid": "12345678-1234-5678-1234-567812345678",
            "expected_entity": "minecraft:zombie",
        })

    def test_attack_entity_accepts_player_and_rejects_unknown_or_other_targets(self) -> None:
        """Reject stale identity and every non-whitelisted entity before mutation."""
        unknown = driver.minecraft_mcp.AttackEntity_Request(
            object_id="missing:entity",
            expected_entity="minecraft:zombie",
        )
        skeleton = driver.minecraft_mcp.AttackEntity_Request(
            object_id=semantic_entity_target(
                entity_uuid="aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa",
                label="minecraft:skeleton",
            ),
            expected_entity="minecraft:skeleton",
        )
        player_id = semantic_entity_target(label="minecraft:player")
        player = driver.minecraft_mcp.AttackEntity_Request(
            object_id=player_id,
            expected_entity="minecraft:player",
        )
        player_result = {
            "killed": True,
            "actual_entity": "minecraft:player",
            "attacks_attempted": 5,
            "attacks_landed": 4,
            "bot_health_before": 20.0,
            "bot_health_after": 14.0,
        }
        with patch.object(driver.client, "request", return_value=player_result) as request:
            response = driver.attack_entity_mcp(player)
        self.assertTrue(response.killed)
        self.assertEqual(response.actual_entity, "minecraft:player")
        self.assertEqual(request.call_args.args[0]["expected_entity"], "minecraft:player")
        with patch.object(driver.client, "request") as request:
            with self.assertRaisesRegex(ValueError, "unknown or stale"):
                driver.attack_entity_mcp(unknown)
            with self.assertRaisesRegex(ValueError, "minecraft:zombie or minecraft:player"):
                driver.attack_entity_mcp(skeleton)
        request.assert_not_called()

    def test_player_until_death_chase_waits_without_response_timeout(self) -> None:
        """Keep the provider socket open while the Mod pursues a permitted player."""
        player = driver.minecraft_mcp.AttackEntity_Request(
            object_id=semantic_entity_target(label="minecraft:player"),
            expected_entity="minecraft:player",
        )
        result = {
            "killed": True,
            "actual_entity": "minecraft:player",
            "attacks_attempted": 40,
            "attacks_landed": 20,
            "bot_health_before": 20.0,
            "bot_health_after": 10.0,
        }
        with patch.dict(os.environ, {
            "RBNX_MINECRAFT_PLAYER_CHASE_MODE": "until_death",
        }), patch.object(driver, "action_request", return_value=result) as request:
            response = driver.attack_entity_mcp(player)
        self.assertTrue(response.killed)
        self.assertTrue(request.call_args.kwargs["wait_until_response"])

    def test_deposit_item_requires_exact_requested_count_changes(self) -> None:
        """Forward any registry-shaped item ID and verify both requested deltas."""
        message = driver.minecraft_mcp.DepositItemV2_Request(
            object_id=semantic_target(), item="minecraft:glass_bottle", count=3,
        )
        result = {
            "transferred_count": 3,
            "player_count_before": 5,
            "player_count_after": 2,
            "container_count_before": 5,
            "container_count_after": 8,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.deposit_item_mcp(message)
        self.assertEqual(response.transferred_count, 3)
        self.assertEqual((response.player_count_after, response.container_count_after), (2, 8))
        self.assertEqual(request.call_args.args[0]["item"], "minecraft:glass_bottle")
        self.assertEqual(request.call_args.args[0]["count"], 3)

        result["container_count_after"] = 7
        with patch.object(driver.client, "request", return_value=result):
            with self.assertRaisesRegex(RuntimeError, "container counts"):
                driver.deposit_item_mcp(message)

    def test_deposit_item_accepts_other_registry_shaped_item(self) -> None:
        """Do not retain the old dirt and crafting-table whitelist in Python."""
        message = driver.minecraft_mcp.DepositItemV2_Request(
            object_id=semantic_target(), item="minecraft:stone", count=1,
        )
        result = {
            "transferred_count": 1,
            "player_count_before": 1,
            "player_count_after": 0,
            "container_count_before": 0,
            "container_count_after": 1,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.deposit_item_mcp(message)
        self.assertEqual(response.container_count_after, 1)
        self.assertEqual(request.call_args.args[0]["item"], "minecraft:stone")

    def test_withdraw_item_requires_exact_requested_count_changes(self) -> None:
        """Forward an arbitrary registered item and verify both count deltas."""
        message = driver.minecraft_mcp.WithdrawItemV2_Request(
            object_id=semantic_target(), item="minecraft:iron_ingot", count=3,
        )
        result = {
            "transferred_count": 3,
            "player_count_before": 2,
            "player_count_after": 5,
            "container_count_before": 10,
            "container_count_after": 7,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.withdraw_item_mcp(message)
        self.assertEqual(response.transferred_count, 3)
        self.assertEqual((response.player_count_after, response.container_count_after), (5, 7))
        self.assertEqual(
            request.call_args.args[0],
            {
                "cmd": "withdraw_item",
                "x": 2,
                "y": 64,
                "z": 1,
                "item": "minecraft:iron_ingot",
                "count": 3,
            },
        )

        result["container_count_after"] = 8
        with patch.object(driver.client, "request", return_value=result):
            with self.assertRaisesRegex(RuntimeError, "container counts"):
                driver.withdraw_item_mcp(message)

    def test_inspect_container_returns_exact_read_only_slots(self) -> None:
        """Resolve a Scene chest and validate every returned container slot."""
        message = driver.minecraft_mcp.InspectContainerV2_Request(
            object_id=semantic_target(),
        )
        result = {
            "container_type": "minecraft:chest",
            "slot_count": 3,
            "slots": [
                {"slot": 0, "item": "minecraft:crafting_table", "count": 1},
                {"slot": 1, "item": "minecraft:air", "count": 0},
                {"slot": 2, "item": "minecraft:glass_bottle", "count": 3},
            ],
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.inspect_container_mcp(message)
        self.assertEqual(response.container_type, "minecraft:chest")
        self.assertEqual(response.slot_count, 3)
        self.assertEqual(response.slots[0].item, "minecraft:crafting_table")
        self.assertEqual(response.slots[2].count, 3)
        self.assertEqual(request.call_args.args[0], {
            "cmd": "inspect_container", "x": 2, "y": 64, "z": 1,
        })

        result["slots"][1] = {"slot": 1, "item": "minecraft:air", "count": 1}
        with patch.object(driver.client, "request", return_value=result):
            with self.assertRaisesRegex(RuntimeError, "empty slot"):
                driver.inspect_container_mcp(message)

    def test_withdraw_item_rejects_zero_before_request(self) -> None:
        """Require a positive quantity at the capability boundary."""
        message = driver.minecraft_mcp.WithdrawItemV2_Request(
            item="minecraft:iron_ingot", count=0,
        )
        with patch.object(driver.client, "request") as request:
            with self.assertRaisesRegex(ValueError, "count"):
                driver.withdraw_item_mcp(message)
        request.assert_not_called()

    def test_withdraw_item_preserves_absent_item_error(self) -> None:
        """Expose the Mod's actionable no-item error without rewriting it."""
        message = driver.minecraft_mcp.WithdrawItemV2_Request(
            object_id=semantic_target(), item="minecraft:diamond", count=1,
        )
        with patch.object(
            driver.client,
            "request",
            side_effect=RuntimeError("chest contains no minecraft:diamond"),
        ):
            with self.assertRaisesRegex(
                RuntimeError,
                "chest contains no minecraft:diamond",
            ):
                driver.withdraw_item_mcp(message)


    def test_withdraw_mod_checks_availability_before_clicking_items(self) -> None:
        """Keep absent and insufficient-item failures non-mutating."""
        source_path = (
            Path(__file__).resolve().parents[1]
            / "src"
            / "main"
            / "java"
            / "com"
            / "robonix"
            / "minecraftmod"
            / "MinecraftActions.java"
        )
        source = source_path.read_text(encoding="utf-8")
        withdraw = source[
            source.index("private void tickWithdraw"):
            source.index(
                "private static void pickNextWithdrawSource",
                source.index("private void tickWithdraw"),
            )
        ]
        self.assertLess(
            withdraw.index("chest contains no "),
            withdraw.index("pickNextWithdrawSource"),
        )
        self.assertIn("chest contains only ", withdraw)
        self.assertIn("player main inventory can hold only ", withdraw)

    def test_withdraw_requires_live_crosshair_on_requested_chest(self) -> None:
        """Keep a reachable crosshair miss distinct from an out-of-reach target."""
        source_path = (
            Path(__file__).resolve().parents[1]
            / "src"
            / "main"
            / "java"
            / "com"
            / "robonix"
            / "minecraftmod"
            / "MinecraftActions.java"
        )
        source = source_path.read_text(encoding="utf-8")
        withdraw = source[
            source.index("public CompletableFuture<JsonObject> withdrawItem"):
            source.index(
                "public CompletableFuture<JsonObject> fillWaterBottles",
                source.index("public CompletableFuture<JsonObject> withdrawItem"),
            )
        ]
        validation = source[
            source.index("private static BlockHitResult validateDepositTarget"):
            source.index(
                "private static BlockHitResult validateCauldronTarget",
                source.index("private static BlockHitResult validateDepositTarget"),
            )
        ]
        self.assertIn("validateDepositTarget", withdraw)
        self.assertIn("target block is outside interaction reach", validation)
        self.assertIn("crosshair is not aimed at target chest", validation)
        self.assertLess(
            validation.index("target block is outside interaction reach"),
            validation.index("crosshair is not aimed at target chest"),
        )

    def test_fill_water_bottles_verifies_bottle_and_level_deltas(self) -> None:
        """Return only a synchronized exact two-bottle fill."""
        message = driver.minecraft_mcp.FillWaterBottlesV2_Request(
            object_id=semantic_target(), count=2,
        )
        result = {
            "filled_count": 2,
            "empty_bottles_before": 3,
            "empty_bottles_after": 1,
            "water_bottles_before": 0,
            "water_bottles_after": 2,
            "cauldron_level_before": 3,
            "cauldron_level_after": 1,
        }
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.fill_water_bottles_mcp(message)
        self.assertEqual(response.filled_count, 2)
        self.assertEqual(response.water_bottles_after, 2)
        self.assertEqual(response.cauldron_level_after, 1)
        self.assertEqual(
            request.call_args.args[0],
            {"cmd": "fill_water_bottles", "x": 2, "y": 64, "z": 1, "count": 2},
        )

        result["water_bottles_after"] = 1
        with patch.object(driver.client, "request", return_value=result):
            with self.assertRaisesRegex(RuntimeError, "water bottle counts"):
                driver.fill_water_bottles_mcp(message)

    def test_fill_water_bottles_rejects_impossible_count_before_request(self) -> None:
        """A vanilla water cauldron can supply at most three bottles."""
        message = driver.minecraft_mcp.FillWaterBottlesV2_Request(count=4)
        with patch.object(driver.client, "request") as request:
            with self.assertRaisesRegex(ValueError, "count"):
                driver.fill_water_bottles_mcp(message)
        request.assert_not_called()

    def test_fill_water_bottles_preserves_missing_bottle_error(self) -> None:
        """Expose an actionable empty-bottle precondition failure."""
        message = driver.minecraft_mcp.FillWaterBottlesV2_Request(
            object_id=semantic_target(), count=1,
        )
        with patch.object(
            driver.client,
            "request",
            side_effect=RuntimeError(
                "player main inventory contains no minecraft:glass_bottle"
            ),
        ):
            with self.assertRaisesRegex(RuntimeError, "contains no minecraft:glass_bottle"):
                driver.fill_water_bottles_mcp(message)

    def test_fill_mod_checks_all_preconditions_before_cauldron_use(self) -> None:
        """Keep water-level, bottle-count, and capacity failures non-mutating."""
        source_path = (
            Path(__file__).resolve().parents[1]
            / "src"
            / "main"
            / "java"
            / "com"
            / "robonix"
            / "minecraftmod"
            / "MinecraftActions.java"
        )
        source = source_path.read_text(encoding="utf-8")
        setup = source[
            source.index("public CompletableFuture<JsonObject> fillWaterBottles"):
            source.index(
                "public void onClientTick",
                source.index("public CompletableFuture<JsonObject> fillWaterBottles"),
            )
        ]
        self.assertIn("Blocks.WATER_CAULDRON", setup)
        self.assertIn("LayeredCauldronBlock.LEVEL", setup)
        self.assertIn("minecraft:glass_bottle", setup)
        self.assertIn("mainInventoryEmptySlots", setup)
        self.assertNotIn("useItemOn", setup)


    def test_target_identity_docs_forbid_coordinate_guessing(self) -> None:
        """Keep stable target identity visible to Pilot in every v2 action."""
        package_root = Path(__file__).resolve().parents[1]
        capability_doc = (package_root / "CAPABILITY.md").read_text(encoding="utf-8")
        self.assertIn("robonix/system/scene/list_objects", capability_doc)
        self.assertIn("copy that stable `id`", capability_doc)
        self.assertIn("reports the player's position, not", capability_doc)
        self.assertIn("Scene coordinates and `goal_near` poses", capability_doc)

        for name in (
            "aim_at_block.v2.toml",
            "deposit_item.v2.toml",
            "withdraw_item.v2.toml",
            "inspect_container.v2.toml",
            "fill_water_bottles.v2.toml",
        ):
            with (package_root / "capabilities" / "minecraft" / name).open("rb") as stream:
                description = tomllib.load(stream)["contract"]["description"]
            self.assertIn("robonix/system/scene/list_objects", description, name)
            self.assertIn("stable id", description, name)
            self.assertIn("minecraft/get_state", description, name)
            self.assertIn("scene coordinates", description.lower(), name)
            self.assertIn("unknown or stale", description.lower(), name)

    def test_live_mcp_descriptions_require_scene_target_provenance(self) -> None:
        """Expose coordinate-source constraints in the descriptions Pilot sees."""
        for operation in (
            driver.aim_at_block_mcp,
            driver.deposit_item_mcp,
            driver.withdraw_item_mcp,
            driver.inspect_container_mcp,
            driver.fill_water_bottles_mcp,
        ):
            description = " ".join((operation.__doc__ or "").split())
            self.assertIn("MUST call ``scene_list_objects``", description)
            self.assertIn("stable ``id``", description)
            self.assertIn("minecraft_get_state", description)
            self.assertIn("cannot supply this ID", description)
            self.assertIn("object_id", description)

        state_description = " ".join((driver.get_state_mcp.__doc__ or "").split())
        self.assertIn("belongs to the Bot/player", state_description)
        self.assertIn("MUST NOT copy or adapt", state_description)
        self.assertIn("MUST call ``scene_list_objects``", state_description)
        self.assertIn("Never infer a target from the Bot's position", state_description)

    def test_action_timeout_remains_longer_than_mod_deadline(self) -> None:
        """Override a short general timeout for timing-sensitive item actions."""
        previous = driver.client.timeout
        driver.client.timeout = 1.0
        try:
            with patch.object(driver.client, "request", return_value={}) as request:
                driver.action_request({"cmd": "inventory"})
        finally:
            driver.client.timeout = previous
        request.assert_called_once_with(
            {"cmd": "inventory"},
            timeout_sec=driver.ACTION_REQUEST_TIMEOUT_SEC,
        )

    def test_request_round_trip(self) -> None:
        """Preserve request ids and return the Mod result object."""
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        port = listener.getsockname()[1]

        def serve() -> None:
            """Return one valid response from a temporary loopback listener."""
            with listener:
                connection, _ = listener.accept()
                with connection:
                    request = json.loads(connection.recv(4096).split(b"\n", 1)[0])
                    response = {"id": request["id"], "ok": True, "result": {"health": 20}}
                    connection.sendall(json.dumps(response).encode("utf-8") + b"\n")

        thread = threading.Thread(target=serve)
        thread.start()
        client = MinecraftModClient()
        client.port = port
        self.assertEqual(client.request({"cmd": "observe"}), {"health": 20})
        thread.join(timeout=2)
        self.assertFalse(thread.is_alive())

    def test_client_rejects_unsafe_request_timeout(self) -> None:
        """Reject request deadlines that are non-finite, non-positive, or excessive."""
        for value in ("nan", "inf", "0", "301"):
            with self.subTest(value=value), patch.dict(
                os.environ,
                {"RBNX_MINECRAFT_MOD_TIMEOUT_SEC": value},
            ):
                with self.assertRaises(ValueError):
                    MinecraftModClient()

    def test_rendered_view_to_image(self) -> None:
        """Decode the confirmed JPEG response shape without modifying bytes."""
        jpeg = b"\xff\xd8test\xff\xd9"
        result = {
            "renderedView": {
                "width": 320,
                "height": 180,
                "image": {
                    "dataUrl": "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii"),
                },
            },
        }
        image = rendered_view_to_image(result)
        self.assertEqual(image.encoding, "jpeg")
        self.assertEqual((image.width, image.height), (320, 180))
        self.assertEqual(image.data, jpeg)

    def test_rendered_view_to_rgb_image_is_uncompressed(self) -> None:
        """Decode the snapshot JPEG into the continuous RGB8 wire shape."""
        buffer = BytesIO()
        PILImage.new("RGB", (2, 1), (20, 40, 60)).save(buffer, format="JPEG")
        result = {
            "renderedView": {
                "width": 2,
                "height": 1,
                "image": {
                    "dataUrl": "data:image/jpeg;base64,"
                    + base64.b64encode(buffer.getvalue()).decode("ascii"),
                },
            },
        }
        image = rendered_view_to_rgb_image(result)
        self.assertEqual((image.encoding, image.step), ("rgb8", 6))
        self.assertEqual((image.width, image.height, len(image.data)), (2, 1, 6))
        self.assertEqual(image.header.frame_id, driver.camera_frame_id)
        self.assertTrue(all(abs(actual - expected) <= 2 for actual, expected in zip(
            image.data[:3], (20, 40, 60), strict=True,
        )))

    def test_depth_view_to_image_preserves_float_payload(self) -> None:
        """Return raw little-endian 32FC1 bytes with exact dimensions."""
        depth = b"\x00\x00\x80?\x00\x00\x00@"
        result = {
            "depthView": {
                "width": 2,
                "height": 1,
                "timestampMs": 1_700_000_000_123,
                "image": {
                    "encoding": "32FC1",
                    "dataUrl": "data:application/octet-stream;base64,"
                    + base64.b64encode(depth).decode("ascii"),
                },
            },
        }
        image = depth_view_to_image(result)
        self.assertEqual((image.width, image.height, image.step), (2, 1, 8))
        self.assertEqual((image.encoding, image.is_bigendian), ("32FC1", 0))
        self.assertEqual(image.data, depth)
        self.assertEqual(image.header.stamp.sec, 1_700_000_000)
        self.assertAlmostEqual(image.header.stamp.nanosec, 123_000_000, delta=1000)

    def test_depth_view_to_image_rejects_wrong_payload_size(self) -> None:
        """Surface a zero-size error image for a truncated depth payload."""
        result = {
            "depthView": {
                "width": 2,
                "height": 1,
                "image": {
                    "encoding": "32FC1",
                    "dataUrl": "data:application/octet-stream;base64,AAAAAA==",
                },
            },
        }
        image = depth_view_to_image(result)
        self.assertEqual((image.width, image.height, image.encoding), (0, 0, "error"))

    def test_observation_pose_uses_ros_enu_view_origin(self) -> None:
        """Map Minecraft east/south position and north-zero yaw into ROS ENU."""
        observation = {
            "position": {"x": 4.0, "y": 64.0, "z": 3.0},
            "yaw": 0.0,
            "pitch": 0.25,
        }
        x, y, z, yaw, pitch = observation_pose(observation)
        self.assertEqual((x, y), (4.0, -3.0))
        self.assertAlmostEqual(z, 65.62)
        self.assertAlmostEqual(yaw, math.pi / 2.0)
        self.assertEqual(pitch, 0.25)

    def test_observation_timestamp_uses_client_capture_time(self) -> None:
        """Convert the existing client observation timestamp into ROS Unix time."""
        timestamp = observation_timestamp({"timestamp": "2023-11-14T22:13:20.123Z"})
        self.assertAlmostEqual(timestamp, 1_700_000_000.123, places=3)
        with self.assertRaisesRegex(ValueError, "timestamp"):
            observation_timestamp({"timestamp": ""})


    def test_semantic_objects_payload_converts_block_centers_to_ros_enu(self) -> None:
        """Publish exact labels and centered block coordinates in the odometry frame."""
        payload = semantic_objects_payload({
            "timestamp": "2023-11-14T22:13:20.123Z",
            "semanticBlocks": [{
                "id": "minecraft:overworld@4,64,3",
                "name": "minecraft:crafting_table",
                "position": {"x": 4, "y": 64, "z": 3},
                "lastSeen": "2023-11-14T22:13:19.000Z",
            }],
        })
        self.assertEqual(payload["frame_id"], driver.odom_frame_id)
        self.assertEqual(payload["objects"][0]["label"], "minecraft:crafting_table")
        self.assertEqual(
            payload["objects"][0]["id"],
            f"{driver.minecraft_mod.id}/minecraft:overworld@4,64,3",
        )
        self.assertEqual(
            (payload["objects"][0]["x"], payload["objects"][0]["y"], payload["objects"][0]["z"]),
            (4.5, -3.5, 64.5),
        )
        self.assertEqual(payload["objects"][0]["last_seen_unix"], 1_699_999_999.0)
        self.assertEqual(
            tuple(payload["objects"][0][name] for name in ("size_x", "size_y", "size_z")),
            (1.0, 1.0, 1.0),
        )
        self.assertEqual(
            driver.native_block_pos(
                f"{driver.minecraft_mod.id}/minecraft:overworld@4,64,3",
            ),
            (4, 64, 3),
        )

    def test_semantic_objects_payload_tracks_moving_zombie_by_uuid(self) -> None:
        """Publish entity centre and geometry while retaining only native UUID identity."""
        entity_uuid = "12345678-1234-5678-1234-567812345678"
        payload = semantic_objects_payload({
            "timestamp": "2023-11-14T22:13:20.123Z",
            "semanticBlocks": [],
            "nearbyEntities": [{
                "id": f"entity:minecraft:overworld@{entity_uuid}",
                "uuid": entity_uuid,
                "name": "minecraft:zombie",
                "position": {"x": 4.0, "y": 65.0, "z": 3.0},
                "yaw": 0.0,
                "width": 0.6,
                "height": 1.95,
                "depth": 0.6,
                "lastSeen": "2023-11-14T22:13:20.123Z",
            }],
        })
        obj = payload["objects"][0]
        self.assertEqual(obj["label"], "minecraft:zombie")
        self.assertEqual((obj["x"], obj["y"], obj["z"]), (4.0, -3.0, 65.0))
        self.assertAlmostEqual(obj["yaw"], math.pi / 2.0)
        self.assertEqual(
            (obj["size_x"], obj["size_y"], obj["size_z"]),
            (0.6, 0.6, 1.95),
        )
        self.assertEqual(
            driver.native_entity_target(obj["id"], "minecraft:zombie"),
            (entity_uuid, "minecraft:zombie"),
        )

        semantic_objects_payload({
            "timestamp": "2023-11-14T22:13:21.123Z",
            "semanticBlocks": [],
            "nearbyEntities": [],
        })
        with self.assertRaisesRegex(ValueError, "unknown or stale"):
            driver.native_entity_target(obj["id"], "minecraft:zombie")

    def test_mod_combat_is_uuid_bound_bounded_and_policy_guarded(self) -> None:
        """Keep combat policy in the Minecraft Mod rather than Scene."""
        root = Path(__file__).resolve().parents[1]
        actions = (
            root / "src/main/java/com/robonix/minecraftmod/MinecraftActions.java"
        ).read_text(encoding="utf-8")
        observation = (
            root / "src/main/java/com/robonix/minecraftmod/ObservationFactory.java"
        ).read_text(encoding="utf-8")
        self.assertIn("UUID.fromString(entityUuid)", actions)
        self.assertIn("MAX_ATTACK_ATTEMPTS = 30", actions)
        self.assertIn("MIN_COMBAT_HEALTH = 4.0F", actions)
        self.assertIn("FULL_ATTACK_STRENGTH = 0.999F", actions)
        self.assertIn("MIN_ATTACK_INTERVAL_NANOS = 650_000_000L", actions)
        self.assertIn("getAttackStrengthScale(0.0F) < FULL_ATTACK_STRENGTH", actions)
        self.assertIn("living.hurtTime > 0", actions)
        self.assertIn("!action.attackIntervalElapsed(now)", actions)
        self.assertIn("minecraft.gameMode.attack(player, entity)", actions)
        self.assertIn("ATTACKABLE_ENTITIES = Set.of(ZOMBIE, PLAYER)", actions)
        self.assertIn("PlayerCombatPolicy.permits(target)", actions)
        self.assertIn("chaseUntilDeath ? Long.MAX_VALUE", actions)
        self.assertIn("!action.chaseUntilDeath()", actions)
        self.assertIn(
            "!action.chaseUntilDeath() && !hasSafeCombatStep", actions,
        )
        self.assertIn("SEMANTIC_ENTITY_WHITELIST = Set.of", observation)
        self.assertIn('"minecraft:zombie"', observation)
        self.assertIn('"minecraft:player"', observation)
        self.assertIn("PlayerCombatPolicy.permits(targetPlayer)", observation)
        policy = (
            root / "src/main/java/com/robonix/minecraftmod/PlayerCombatPolicy.java"
        ).read_text(encoding="utf-8")
        self.assertIn('MODE_ENV = "RBNX_MINECRAFT_PLAYER_ATTACK_MODE"', policy)
        self.assertIn('CHASE_MODE_ENV = "RBNX_MINECRAFT_PLAYER_CHASE_MODE"', policy)
        self.assertIn('equalsIgnoreCase("until_death")', policy)
        self.assertIn('mode.equals("all")', policy)
        self.assertIn('mode.equals("allowlist")', policy)
        self.assertIn('Set.of("disabled", "allowlist", "all")', policy)
        self.assertIn('getOrDefault(ENABLED_ENV, "false")', policy)
        self.assertIn('getOrDefault(ALLOWLIST_ENV, "")', policy)
        self.assertIn("allowed.contains(target.getUUID().toString()", policy)
        self.assertIn("allowed.contains(target.getGameProfile().getName()", policy)

    def test_semantic_whitelist_distinguishes_empty_and_water_cauldrons(self) -> None:
        """Keep both cauldron block-state registry names visible to Scene."""
        source_path = (
            Path(__file__).resolve().parents[1]
            / "src"
            / "main"
            / "java"
            / "com"
            / "robonix"
            / "minecraftmod"
            / "ObservationFactory.java"
        )
        source = source_path.read_text(encoding="utf-8")
        whitelist = source[
            source.index("SEMANTIC_BLOCK_WHITELIST"):
            source.index("DISCOVERED_BLOCKS")
        ]
        self.assertIn('"minecraft:cauldron"', whitelist)
        self.assertIn('"minecraft:water_cauldron"', whitelist)

    def test_view_quaternion_is_normalized(self) -> None:
        """Represent yaw and positive-down pitch with the expected ROS axes."""
        quaternion = quaternion_from_yaw_pitch(math.pi / 2.0, 0.25)
        self.assertAlmostEqual(sum(value * value for value in quaternion), 1.0)
        neutral = quaternion_from_yaw_pitch(0.0, 0.0)
        self.assertEqual(neutral, (-0.0, 0.0, 0.0, 1.0))
        down = quaternion_from_yaw_pitch(0.0, math.pi / 2.0)
        self.assertAlmostEqual(down[1], math.sqrt(0.5))
        self.assertAlmostEqual(down[3], math.sqrt(0.5))

    def test_camera_quaternion_carries_pitch_after_optical_axis_conversion(self) -> None:
        """Keep head pitch on the camera child while the navigation base stays level."""
        neutral = camera_quaternion_from_pitch(0.0)
        self.assertEqual(neutral, (-0.5, 0.5, -0.5, 0.5))
        pitched = camera_quaternion_from_pitch(0.4)
        self.assertAlmostEqual(sum(value * value for value in pitched), 1.0)
        self.assertNotEqual(pitched, neutral)

    def test_configured_frequency_rejects_nonfinite_or_out_of_range(self) -> None:
        """Reject rates that would kill a worker or create a tight request loop."""
        for value in ("nan", "inf", "0", "61"):
            with self.subTest(value=value), patch.dict(os.environ, {"TEST_STREAM_HZ": value}):
                with self.assertRaises(ValueError):
                    configured_frequency("TEST_STREAM_HZ", 5.0)

    def test_configured_eye_height_preserves_zero_and_rejects_invalid_values(self) -> None:
        """Accept an explicit zero while rejecting non-finite or implausible heights."""
        self.assertEqual(configured_eye_height({"eye_height": 0.0}), 0.0)
        for value in ("nan", "inf", "-0.1", "3.1"):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    configured_eye_height({"eye_height": value})

    def test_search_area_configuration_is_system_owned_and_bounded(self) -> None:
        """Load area-search budgets and defaults and reject unsafe values."""
        self.assertEqual(configured_search_area({}), (2048, 262144, 64, 8.0, 32, 32.0))
        self.assertEqual(configured_search_area({
            "search_area_blocks_per_tick": 4096,
            "search_area_max_blocks": 65536,
            "search_area_los_per_tick": 32,
            "search_area_default_timeout_s": 5.0,
            "search_area_default_max_results": 16,
            "search_area_default_max_distance_m": 16.0,
        }), (4096, 65536, 32, 5.0, 16, 16.0))
        invalid = (
            {"search_area_blocks_per_tick": 255},
            {"search_area_blocks_per_tick": 16385},
            {"search_area_max_blocks": 0},
            {"search_area_max_blocks": 1_048_577},
            {"search_area_los_per_tick": True},
            {"search_area_default_timeout_s": 15.5},
            {"search_area_default_max_results": 65},
            {"search_area_default_max_distance_m": 48.5},
        )
        for config in invalid:
            with self.subTest(config=config), self.assertRaises(ValueError):
                configured_search_area(config)

    def test_search_area_for_object_maps_visible_match_and_refreshes_scene(self) -> None:
        """Forward defaults, prefix registered IDs, and refresh the observation once."""
        message = driver.minecraft_mcp.SearchAreaForObject_Request(
            points_xy=[0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0],
            vertical_radius=4,
            target_labels=["minecraft:chest"],
            max_distance_m=0.0,
            timeout_s=0.0,
            max_results=0,
        )
        observation = {
            "semanticBlocks": [],
            "nearbyEntities": [],
            "timestamp": "2026-11-15T00:00:00Z",
            "simTimeNanos": 1,
            "captureSequence": 1,
        }
        with patch.object(
            driver.client,
            "request",
            side_effect=[_search_result(), observation],
        ) as request:
            response = driver.search_area_for_object_mcp(message)
        sent = request.call_args_list[0].args[0]
        self.assertEqual(sent["cmd"], "search_area_for_object")
        self.assertEqual(sent["points_xy"], [0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0])
        self.assertEqual(sent["vertical_radius"], 4)
        self.assertEqual(sent["target_labels"], ["minecraft:chest"])
        self.assertEqual(sent["max_distance_m"], 32.0)
        self.assertEqual(sent["timeout_s"], 8.0)
        self.assertEqual(sent["max_results"], 32)
        self.assertEqual(sent["blocks_per_tick"], driver.search_area_blocks_per_tick)
        self.assertEqual(sent["max_blocks"], driver.search_area_max_blocks)
        self.assertEqual(sent["los_per_tick"], driver.search_area_los_per_tick)
        self.assertEqual(request.call_args_list[1].args[0], {"cmd": "observe"})
        self.assertTrue(response.found)
        self.assertFalse(response.timed_out)
        self.assertEqual(response.dimension, "minecraft:overworld")
        match = response.matches[0]
        self.assertEqual(match.object_id, "minecraft_mod/minecraft:overworld@4,64,-7")
        self.assertEqual((match.label, match.x, match.y, match.z), ("minecraft:chest", 4, 64, -7))
        self.assertAlmostEqual(match.distance_m, 3.5)
        self.assertTrue(match.registered)

    def test_search_area_for_object_returns_unregistered_coordinates_only(self) -> None:
        """Return native coordinates but no Scene ID for non-whitelisted labels."""
        message = driver.minecraft_mcp.SearchAreaForObject_Request(
            points_xy=[0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0],
            vertical_radius=0,
            target_labels=["minecraft:dirt"],
            max_distance_m=8.0,
            timeout_s=2.0,
            max_results=1,
        )
        result = _search_result(
            truncated=True,
            matches=[{
                "label": "minecraft:dirt",
                "x": 4,
                "y": 64,
                "z": -7,
                "distance_m": 3.5,
                "registered": False,
            }],
        )
        with patch.object(driver.client, "request", return_value=result) as request:
            response = driver.search_area_for_object_mcp(message)
        self.assertFalse(response.matches[0].registered)
        self.assertEqual(response.matches[0].object_id, "")
        request.assert_called_once()

    def test_search_area_for_object_keeps_matches_on_partial_timeout(self) -> None:
        """Treat a timed-out scan with visible matches as a successful partial result."""
        message = driver.minecraft_mcp.SearchAreaForObject_Request(
            points_xy=[0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0],
            vertical_radius=4,
            target_labels=["minecraft:chest"],
        )
        result = _search_result(
            timed_out=True,
            scanned_blocks=50,
            detail="found 1 target block; search timed out before completing the area",
        )
        with patch.object(
            driver.client,
            "request",
            side_effect=[result, {"semanticBlocks": [], "nearbyEntities": []}],
        ):
            response = driver.search_area_for_object_mcp(message)
        self.assertTrue(response.found)
        self.assertTrue(response.timed_out)
        self.assertFalse(response.truncated)
        self.assertEqual(response.scanned_blocks, 50)
        self.assertIn("timed out", response.detail)

    def test_search_area_for_object_tolerates_observation_refresh_failure(self) -> None:
        """Return verified matches even when the optional Scene refresh fails."""
        message = driver.minecraft_mcp.SearchAreaForObject_Request(
            points_xy=[0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0],
            vertical_radius=4,
            target_labels=["minecraft:chest"],
        )
        with patch.object(
            driver.client,
            "request",
            side_effect=[_search_result(), RuntimeError("observe unavailable")],
        ):
            response = driver.search_area_for_object_mcp(message)
        self.assertTrue(response.found)
        self.assertEqual(len(response.matches), 1)
        self.assertIn("observation refresh failed", response.detail)

    def test_search_area_for_object_rejects_invalid_requests(self) -> None:
        """Validate the polygon and every bounded request field before the Mod call."""
        base = {
            "points_xy": [0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0],
            "vertical_radius": 4,
            "target_labels": ["minecraft:chest"],
            "max_distance_m": 0.0,
            "timeout_s": 0.0,
            "max_results": 0,
        }
        invalid = (
            {"points_xy": [0.0, 0.0, 1.0, 0.0, 1.0]},
            {"points_xy": [0.0, 0.0, 1.0, 0.0]},
            {"points_xy": [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0] * 33},
            {"points_xy": [0.0, 0.0, 1.0, float("nan"), 1.0, 1.0]},
            {"points_xy": [0.0, 0.0, 1.0, 0.0, 2.0, 0.0]},
            {"vertical_radius": -1},
            {"vertical_radius": 17},
            {"target_labels": []},
            {"target_labels": ["minecraft:chest"] * 9},
            {"target_labels": ["Minecraft:Chest"]},
            {"max_distance_m": 0.5},
            {"max_distance_m": 49.0},
            {"timeout_s": 15.5},
            {"max_results": 65},
        )
        for override in invalid:
            message = driver.minecraft_mcp.SearchAreaForObject_Request(**{**base, **override})
            with self.subTest(override=override), patch.object(driver.client, "request") as request:
                with self.assertRaises(ValueError):
                    driver.search_area_for_object_mcp(message)
                request.assert_not_called()

    def test_search_area_for_object_rejects_malformed_mod_response(self) -> None:
        """Fail closed on impossible counts, labels, and registration flags."""
        message = driver.minecraft_mcp.SearchAreaForObject_Request(
            points_xy=[0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0],
            vertical_radius=4,
            target_labels=["minecraft:chest"],
        )
        valid_match = {
            "label": "minecraft:chest",
            "x": 4,
            "y": 64,
            "z": -7,
            "distance_m": 3.5,
            "registered": True,
        }
        results = (
            _search_result(found="yes"),
            _search_result(candidate_blocks=-1),
            _search_result(scanned_blocks=101),
            _search_result(skipped_unloaded_chunks=101),
            _search_result(truncated=True),
            _search_result(timed_out=True, truncated=True),
            _search_result(matches=[valid_match] * 33),
            _search_result(matches=[{**valid_match, "distance_m": float("nan")}]),
            _search_result(matches=[{**valid_match, "label": "minecraft:dirt"}]),
            _search_result(matches=[{**valid_match, "registered": False}]),
            _search_result(matches=[{**valid_match, "x": 1.5}]),
        )
        for result in results:
            with self.subTest(result=result), patch.object(
                driver.client, "request", return_value=result,
            ) as request:
                with self.assertRaises(RuntimeError):
                    driver.search_area_for_object_mcp(message)
                self.assertEqual(request.call_count, 1)

    def test_route_inspection_configuration_is_system_owned_and_bounded(self) -> None:
        """Load corridor geometry from provider config and reject unsafe values."""
        self.assertEqual(configured_route_inspection({}), (0.8, 0.25, 64))
        self.assertEqual(configured_route_inspection({
            "route_inspection_half_width_m": 0.5,
            "route_inspection_sample_spacing_m": 0.1,
            "route_inspection_max_blocks": 32,
        }), (0.5, 0.1, 32))
        invalid = (
            {"route_inspection_half_width_m": 1.6},
            {"route_inspection_sample_spacing_m": 0.0},
            {"route_inspection_max_blocks": True},
            {"route_inspection_max_blocks": 256.5},
        )
        for config in invalid:
            with self.subTest(config=config), self.assertRaises(ValueError):
                configured_route_inspection(config)

    def test_camera_stream_failure_does_not_suppress_depth(self) -> None:
        """Publish depth even when the independent RGB conversion fails."""
        depth = b"\x00\x00\x80?"
        depth_result = {
            "depthView": {
                "width": 1,
                "height": 1,
                "verticalFovDeg": 70.0,
                "image": {
                    "encoding": "32FC1",
                    "dataUrl": "data:application/octet-stream;base64,"
                    + base64.b64encode(depth).decode("ascii"),
                },
            },
        }
        published: list[object] = []

        def publish(_publisher, image) -> None:
            """Record valid output and stop the single test iteration."""
            if image.encoding == "error":
                raise RuntimeError("invalid RGB")
            published.append(image)
            driver.camera_stream_stop.set()

        driver.camera_stream_stop.clear()
        try:
            with (
                patch.object(driver.client, "request", side_effect=[{}, depth_result]),
                patch.object(driver, "publish_intrinsics") as publish_intrinsics,
                patch.object(driver, "publish_ros_image", side_effect=publish),
                patch.object(driver, "log_stream_error"),
            ):
                driver.camera_stream_loop()
        finally:
            driver.camera_stream_stop.clear()
        self.assertEqual([image.encoding for image in published], ["32FC1"])
        stamp = publish_intrinsics.call_args.args[3]
        self.assertEqual(
            (stamp.sec, stamp.nanosec),
            (
                published[0].header.stamp.sec,
                published[0].header.stamp.nanosec,
            ),
        )
        publish_intrinsics.assert_called_once_with(1, 1, 70.0, stamp)


    def test_publish_intrinsics_uses_depth_shape_and_vertical_fov(self) -> None:
        """Publish a latched-compatible pinhole matrix for the captured frame."""
        class FakeCameraInfo:
            """Provide mutable sensor_msgs fields populated by the provider."""

            def __init__(self) -> None:
                """Initialize the ROS message fields needed by the helper."""
                self.header = SimpleNamespace(
                    stamp=SimpleNamespace(sec=0, nanosec=0),
                    frame_id="",
                )
                self.width = 0
                self.height = 0
                self.distortion_model = ""
                self.d: list[float] = []
                self.k: list[float] = []
                self.r: list[float] = []
                self.p: list[float] = []

        sensor_msgs = ModuleType("sensor_msgs")
        sensor_msgs_msg = ModuleType("sensor_msgs.msg")
        sensor_msgs_msg.CameraInfo = FakeCameraInfo
        sensor_msgs.msg = sensor_msgs_msg
        publisher = SimpleNamespace(publish=Mock())
        previous_publisher = driver.intrinsics_publisher
        driver.intrinsics_publisher = publisher
        stamp = SimpleNamespace(sec=123, nanosec=456)
        try:
            with patch.dict(
                sys.modules,
                {"sensor_msgs": sensor_msgs, "sensor_msgs.msg": sensor_msgs_msg},
            ):
                driver.publish_intrinsics(960, 540, 70.0, stamp)
                driver.publish_intrinsics(960, 540, 70.0, stamp)
        finally:
            driver.intrinsics_publisher = previous_publisher
        self.assertEqual(publisher.publish.call_count, 2)
        message = publisher.publish.call_args.args[0]
        focal = 540.0 / (2.0 * math.tan(math.radians(35.0)))
        self.assertEqual((message.width, message.height), (960, 540))
        self.assertEqual(message.header.frame_id, driver.camera_frame_id)
        self.assertEqual(
            (message.header.stamp.sec, message.header.stamp.nanosec),
            (123, 456),
        )
        self.assertAlmostEqual(message.k[0], focal)
        self.assertAlmostEqual(message.k[4], focal)
        self.assertEqual((message.k[2], message.k[5]), (479.5, 269.5))

    def test_publish_odom_maps_frames_pose_and_velocity(self) -> None:
        """Publish matching ENU odometry and odom-to-base TF samples."""
        class FakeOdometry:
            """Provide the nested mutable fields used by publish_odom."""

            def __init__(self) -> None:
                """Create the ROS message fields populated by the provider."""
                vector = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(
                    stamp=SimpleNamespace(sec=0, nanosec=0),
                    frame_id="",
                )
                self.child_frame_id = ""
                self.pose = SimpleNamespace(pose=SimpleNamespace(
                    position=vector(),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                ))
                self.twist = SimpleNamespace(twist=SimpleNamespace(
                    linear=vector(),
                    angular=vector(),
                ))

        class FakeTransformStamped:
            """Provide the nested mutable fields used by the TF broadcaster."""

            def __init__(self) -> None:
                """Create one mutable TransformStamped-shaped object."""
                vector = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(
                    stamp=SimpleNamespace(sec=0, nanosec=0),
                    frame_id="",
                )
                self.child_frame_id = ""
                self.transform = SimpleNamespace(
                    translation=vector(),
                    rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                )

        nav_msgs = ModuleType("nav_msgs")
        nav_msgs_msg = ModuleType("nav_msgs.msg")
        nav_msgs_msg.Odometry = FakeOdometry
        nav_msgs.msg = nav_msgs_msg
        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.TransformStamped = FakeTransformStamped
        geometry_msgs.msg = geometry_msgs_msg
        publisher = SimpleNamespace(publish=Mock())
        broadcaster = SimpleNamespace(sendTransform=Mock())
        extrinsics_publisher = SimpleNamespace(publish=Mock())
        camera_broadcaster = SimpleNamespace(sendTransform=Mock())
        observation = {
            "position": {"x": 4.0, "y": 64.0, "z": 3.0},
            "yaw": 0.0,
            "pitch": 0.4,
        }
        previous_publisher = driver.odom_publisher
        previous_broadcaster = driver.odom_transform_broadcaster
        previous_extrinsics_publisher = driver.extrinsics_publisher
        previous_camera_broadcaster = driver.camera_transform_broadcaster
        previous_sample = driver.previous_odom_sample
        driver.odom_publisher = publisher
        driver.odom_transform_broadcaster = broadcaster
        driver.extrinsics_publisher = extrinsics_publisher
        driver.camera_transform_broadcaster = camera_broadcaster
        driver.previous_odom_sample = (9.0, 4.0, -2.0, math.pi / 2.0)
        try:
            with patch.dict(sys.modules, {
                "geometry_msgs": geometry_msgs,
                "geometry_msgs.msg": geometry_msgs_msg,
                "nav_msgs": nav_msgs,
                "nav_msgs.msg": nav_msgs_msg,
            }):
                driver.publish_odom(observation, timestamp=10.0)
        finally:
            driver.odom_publisher = previous_publisher
            driver.odom_transform_broadcaster = previous_broadcaster
            driver.extrinsics_publisher = previous_extrinsics_publisher
            driver.camera_transform_broadcaster = previous_camera_broadcaster
            driver.previous_odom_sample = previous_sample
        message = publisher.publish.call_args.args[0]
        self.assertEqual((message.header.frame_id, message.child_frame_id), (
            driver.odom_frame_id, driver.base_frame_id,
        ))
        self.assertEqual((message.pose.pose.position.x, message.pose.pose.position.y), (4.0, -3.0))
        self.assertEqual((
            message.pose.pose.orientation.x,
            message.pose.pose.orientation.y,
            message.pose.pose.orientation.z,
            message.pose.pose.orientation.w,
        ), quaternion_from_yaw_pitch(math.pi / 2.0, 0.0))
        self.assertAlmostEqual(message.twist.twist.linear.x, -1.0)
        self.assertAlmostEqual(message.twist.twist.linear.y, 0.0)
        transform = broadcaster.sendTransform.call_args.args[0]
        self.assertEqual(
            (transform.header.stamp.sec, transform.header.stamp.nanosec),
            (message.header.stamp.sec, message.header.stamp.nanosec),
        )
        self.assertEqual((transform.header.frame_id, transform.child_frame_id), (
            driver.odom_frame_id, driver.base_frame_id,
        ))
        self.assertEqual((
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ), (
            message.pose.pose.position.x,
            message.pose.pose.position.y,
            message.pose.pose.position.z,
        ))
        self.assertEqual((
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ), (
            message.pose.pose.orientation.x,
            message.pose.pose.orientation.y,
            message.pose.pose.orientation.z,
            message.pose.pose.orientation.w,
        ))
        camera_transform = camera_broadcaster.sendTransform.call_args.args[0]
        self.assertEqual((camera_transform.header.stamp.sec, camera_transform.header.stamp.nanosec), (
            message.header.stamp.sec, message.header.stamp.nanosec,
        ))
        self.assertEqual((camera_transform.header.frame_id, camera_transform.child_frame_id), (
            driver.base_frame_id, driver.camera_frame_id,
        ))
        self.assertEqual((
            camera_transform.transform.rotation.x,
            camera_transform.transform.rotation.y,
            camera_transform.transform.rotation.z,
            camera_transform.transform.rotation.w,
        ), camera_quaternion_from_pitch(0.4))

    def test_publish_extrinsics_broadcasts_timestamped_pitch_tf(self) -> None:
        """Expose the same pitched camera transform on the contract and TF tree."""
        class FakeTransformStamped:
            """Provide the fixed transform fields populated by the provider."""

            def __init__(self) -> None:
                """Create one mutable TransformStamped-shaped object."""
                self.header = SimpleNamespace(
                    stamp=SimpleNamespace(sec=0, nanosec=0),
                    frame_id="",
                )
                self.child_frame_id = ""
                self.transform = SimpleNamespace(
                    rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                )

        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.TransformStamped = FakeTransformStamped
        geometry_msgs.msg = geometry_msgs_msg
        publisher = SimpleNamespace(publish=Mock())
        broadcaster = SimpleNamespace(sendTransform=Mock())
        previous_publisher = driver.extrinsics_publisher
        previous_broadcaster = driver.camera_transform_broadcaster
        driver.extrinsics_publisher = publisher
        driver.camera_transform_broadcaster = broadcaster
        try:
            with patch.dict(sys.modules, {
                "geometry_msgs": geometry_msgs,
                "geometry_msgs.msg": geometry_msgs_msg,
            }):
                driver.publish_extrinsics(pitch=0.4, timestamp=12.25)
        finally:
            driver.extrinsics_publisher = previous_publisher
            driver.camera_transform_broadcaster = previous_broadcaster
        message = publisher.publish.call_args.args[0]
        broadcaster.sendTransform.assert_called_once_with(message)
        self.assertEqual((message.header.frame_id, message.child_frame_id), (
            driver.base_frame_id, driver.camera_frame_id,
        ))
        self.assertEqual((message.header.stamp.sec, message.header.stamp.nanosec), (
            12, 250_000_000,
        ))
        self.assertEqual((
            message.transform.rotation.x,
            message.transform.rotation.y,
            message.transform.rotation.z,
            message.transform.rotation.w,
        ), camera_quaternion_from_pitch(0.4))

    def test_zero_move_stops_without_forward_motion(self) -> None:
        """Translate an all-zero chassis command to stop rather than forward."""
        command = SimpleNamespace(
            forward_m=0.0,
            rotate_deg=0.0,
            linear_x=0.0,
            linear_y=0.0,
            angular_y=0.0,
            angular_z=0.0,
            duration_sec=0.0,
        )
        with patch("minecraft_mod_driver.driver.client.request", return_value={"position": {}}) as request:
            result = execute_move_command(command)
        request.assert_called_once_with({"cmd": "stop"})
        self.assertEqual(result["status"], "done")

    def test_forward_distance_is_forwarded_without_timing_guess(self) -> None:
        """Preserve the chassis distance for client-position feedback control."""
        command = SimpleNamespace(forward_m=-2.5, rotate_deg=0.0)
        with patch("minecraft_mod_driver.driver.client.request", return_value={"position": {}}) as request:
            result = execute_move_command(command)
        request.assert_called_once_with({"cmd": "move", "direction": "back", "distance": 2.5})
        self.assertEqual(result["status"], "done")

    def test_velocity_fields_map_to_movement_and_view(self) -> None:
        """Forward planar motion and yaw/pitch rates through the existing command."""
        command = SimpleNamespace(
            forward_m=0.0,
            rotate_deg=0.0,
            linear_x=0.5,
            linear_y=-0.25,
            angular_y=0.5,
            angular_z=1.0,
            duration_sec=2.0,
        )
        with patch("minecraft_mod_driver.driver.client.request", return_value={"position": {}}) as request:
            execute_move_command(command)
        sent = request.call_args.args[0]
        self.assertEqual(sent["cmd"], "move")
        self.assertEqual((sent["linear_x"], sent["linear_y"]), (0.5, -0.25))
        self.assertAlmostEqual(sent["yaw_degrees"], math.degrees(2.0))
        self.assertAlmostEqual(sent["pitch_degrees"], math.degrees(1.0))
        self.assertEqual(sent["duration_ms"], 2000)

    def test_move_description_explains_every_supported_direction(self) -> None:
        """Expose signed directions, units, and mode semantics to the VLM."""
        description = " ".join((driver.move_mcp.__doc__ or "").split())
        for expected in (
            "Positive moves forward",
            "negative moves backward",
            "relative total yaw angle in degrees, not an angular speed",
            "Positive turns the view left/counterclockwise",
            "negative turns it right/clockwise",
            "positive/negative `linear_y` strafes left/right",
            "`angular_z` is a yaw rate",
            "both in radians per second",
            "angular rate multiplied by `duration_sec`",
            "`linear_z` and `angular_x` must always be zero",
            "change one axis at a time",
        ):
            self.assertIn(expected, description)

    def test_move_rejects_unsupported_minecraft_axes(self) -> None:
        """Reject generic chassis axes that Minecraft cannot execute."""
        command = SimpleNamespace(linear_z=0.2, angular_x=0.0)
        with patch("minecraft_mod_driver.driver.client.request") as request:
            result = execute_move_command(command)
        request.assert_not_called()
        self.assertIn("linear_z and angular_x are unsupported", result["error"])

    def test_move_rejects_mixed_distance_and_velocity_modes(self) -> None:
        """Reject ambiguous commands instead of silently prioritizing one mode."""
        command = SimpleNamespace(forward_m=1.0, linear_y=0.2)
        with patch("minecraft_mod_driver.driver.client.request") as request:
            result = execute_move_command(command)
        request.assert_not_called()
        self.assertIn("cannot be combined", result["error"])

    def test_velocity_mode_rejects_negative_duration(self) -> None:
        """Reject a duration that would invert integrated view rotation."""
        command = SimpleNamespace(
            forward_m=0.0,
            rotate_deg=0.0,
            linear_x=0.5,
            linear_y=0.0,
            angular_y=0.0,
            angular_z=0.0,
            duration_sec=-1.0,
        )
        with patch("minecraft_mod_driver.driver.client.request") as request:
            result = execute_move_command(command)
        request.assert_not_called()
        self.assertIn("duration_sec", result["error"])

    def test_velocity_mode_uses_default_duration_for_zero(self) -> None:
        """Keep the chassis contract's zero-duration default in velocity mode."""
        command = SimpleNamespace(
            forward_m=0.0,
            rotate_deg=0.0,
            linear_x=0.5,
            linear_y=0.0,
            angular_y=0.0,
            angular_z=0.0,
            duration_sec=0.0,
        )
        with patch("minecraft_mod_driver.driver.client.request", return_value={}) as request:
            execute_move_command(command)
        self.assertEqual(request.call_args.args[0]["duration_ms"], 1000)

    def test_snapshot_request_is_not_blocked_by_movement(self) -> None:
        """Allow independent short-lived sockets to serve a frame during movement."""
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        listener.listen(2)
        port = listener.getsockname()[1]
        move_seen = threading.Event()
        release_move = threading.Event()

        def handle(connection: socket.socket) -> None:
            """Delay movement while answering other commands immediately."""
            with connection:
                request = json.loads(connection.makefile("r", encoding="utf-8").readline())
                if request["cmd"] == "move":
                    move_seen.set()
                    release_move.wait(timeout=2)
                response = {"id": request["id"], "ok": True, "result": {"cmd": request["cmd"]}}
                connection.sendall(json.dumps(response).encode("utf-8") + b"\n")

        def serve() -> None:
            """Accept two commands and process them on separate local workers."""
            workers = []
            with listener:
                for _ in range(2):
                    connection, _ = listener.accept()
                    worker = threading.Thread(target=handle, args=(connection,))
                    worker.start()
                    workers.append(worker)
            for worker in workers:
                worker.join(timeout=2)

        server = threading.Thread(target=serve)
        server.start()
        client = MinecraftModClient()
        client.port = port
        movement = threading.Thread(target=lambda: client.request({"cmd": "move"}))
        movement.start()
        self.assertTrue(move_seen.wait(timeout=1))
        try:
            self.assertEqual(client.request({"cmd": "snapshot"}), {"cmd": "snapshot"})
        finally:
            release_move.set()
        movement.join(timeout=2)
        server.join(timeout=2)
        self.assertFalse(movement.is_alive())
        self.assertFalse(server.is_alive())


    def test_at_point_capabilities_convert_odom_and_dispatch(self) -> None:
        """Pure-sensor *_at_point capabilities convert minecraft_odom to integer block coords."""
        self.assertEqual(driver._odom_point_to_block_pos(10.5, -20.5, -59.5), (10, -60, 20))
        self.assertEqual(driver._odom_point_to_block_pos(-1.2, 3.2, 64.9), (-2, 64, -4))

        aim_req = driver.minecraft_mcp.AimAtOdomPoint_Request(
            odom_x=10.5, odom_y=-20.5, odom_z=-59.5, expected_block="minecraft:chest",
        )
        with patch.object(
            driver.client,
            "request",
            return_value={
                "aimed": True,
                "actual_block": "minecraft:chest",
                "hit_face": "north",
                "final_yaw_deg": 45.0,
                "final_pitch_deg": 15.0,
            },
        ) as req:
            resp = driver.aim_at_odom_point_mcp(aim_req)
        self.assertTrue(resp.aimed)
        self.assertEqual(resp.actual_block, "minecraft:chest")
        self.assertEqual(resp.hit_face, "north")
        self.assertEqual(req.call_args.args[0], {
            "cmd": "aim_at_block", "x": 10, "y": -60, "z": 20, "expected_block": "minecraft:chest",
        })

        insp_req = driver.minecraft_mcp.InspectContainerAtPoint_Request(
            odom_x=10.5, odom_y=-20.5, odom_z=-59.5,
        )
        with patch.object(
            driver.client,
            "request",
            return_value={
                "container_type": "minecraft:chest",
                "slot_count": 1,
                "slots": [{"slot": 0, "item": "minecraft:apple", "count": 4}],
            },
        ) as req:
            resp = driver.inspect_container_at_point_mcp(insp_req)
        self.assertEqual(resp.container_type, "minecraft:chest")
        self.assertEqual(resp.slots[0].item, "minecraft:apple")
        self.assertEqual(req.call_args.args[0], {"cmd": "inspect_container", "x": 10, "y": -60, "z": 20})

        wd_req = driver.minecraft_mcp.WithdrawItemAtPoint_Request(
            odom_x=10.5, odom_y=-20.5, odom_z=-59.5, item="minecraft:apple", count=2,
        )
        with patch.object(
            driver.client,
            "request",
            return_value={
                "transferred_count": 2,
                "player_count_before": 0,
                "player_count_after": 2,
                "container_count_before": 4,
                "container_count_after": 2,
            },
        ) as req:
            resp = driver.withdraw_item_at_point_mcp(wd_req)
        self.assertEqual(resp.transferred_count, 2)
        self.assertEqual(req.call_args.args[0], {
            "cmd": "withdraw_item", "x": 10, "y": -60, "z": 20, "item": "minecraft:apple", "count": 2,
        })

        dep_req = driver.minecraft_mcp.DepositItemAtPoint_Request(
            odom_x=10.5, odom_y=-20.5, odom_z=-59.5, item="minecraft:apple", count=1,
        )
        with patch.object(
            driver.client,
            "request",
            return_value={
                "transferred_count": 1,
                "player_count_before": 2,
                "player_count_after": 1,
                "container_count_before": 2,
                "container_count_after": 3,
            },
        ) as req:
            resp = driver.deposit_item_at_point_mcp(dep_req)
        self.assertEqual(resp.container_count_after, 3)
        self.assertEqual(req.call_args.args[0], {
            "cmd": "deposit_item", "x": 10, "y": -60, "z": 20, "item": "minecraft:apple", "count": 1,
        })

    def test_break_block_has_no_combat_health_guard(self) -> None:
        """Keep MIN_COMBAT_HEALTH scoped to attackEntity, never breakBlock."""
        source_path = (
            Path(__file__).resolve().parents[1]
            / "src"
            / "main"
            / "java"
            / "com"
            / "robonix"
            / "minecraftmod"
            / "MinecraftActions.java"
        )
        source = source_path.read_text(encoding="utf-8")
        break_section = source[
            source.index("public CompletableFuture<JsonObject> breakBlock("):
            source.index("public CompletableFuture<JsonObject> inspectRoutePath(")
        ]
        self.assertNotIn("MIN_COMBAT_HEALTH", break_section)
        attack_section = source[
            source.index("private void tickAttack("):
        ]
        self.assertIn("MIN_COMBAT_HEALTH", attack_section)

    def test_publish_odom_preserves_ground_truth_pose_while_moving(self) -> None:
        """Regression: velocity calculation must never shadow world_x/world_y in ground truth."""
        class FakeOdometry:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.pose = SimpleNamespace(pose=SimpleNamespace(
                    position=vec(),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                ))
                self.twist = SimpleNamespace(twist=SimpleNamespace(linear=vec(), angular=vec()))

        class FakePoseStamped:
            def __init__(self) -> None:
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.pose = SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                )

        class FakeTransformStamped:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.transform = SimpleNamespace(
                    translation=vec(),
                    rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                )

        nav_msgs = ModuleType("nav_msgs")
        nav_msgs_msg = ModuleType("nav_msgs.msg")
        nav_msgs_msg.Odometry = FakeOdometry
        nav_msgs.msg = nav_msgs_msg
        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.TransformStamped = FakeTransformStamped
        geometry_msgs_msg.PoseStamped = FakePoseStamped
        geometry_msgs.msg = geometry_msgs_msg

        odom_pub = SimpleNamespace(publish=Mock())
        truth_pub = SimpleNamespace(publish=Mock())
        broadcaster = SimpleNamespace(sendTransform=Mock())
        obs1 = {"position": {"x": 12.5, "y": 64.0, "z": -8.0}, "yaw": 0.0, "pitch": 0.1}
        obs2 = {"position": {"x": 14.5, "y": 64.0, "z": -8.0}, "yaw": 0.0, "pitch": 0.1}

        saved = (
            driver.odom_publisher,
            driver.ground_truth_publisher,
            driver.odom_transform_broadcaster,
            driver.extrinsics_publisher,
            driver.camera_transform_broadcaster,
        )
        driver.odom_publisher = odom_pub
        driver.ground_truth_publisher = truth_pub
        driver.odom_transform_broadcaster = broadcaster
        driver.extrinsics_publisher = None
        driver.camera_transform_broadcaster = None
        driver.previous_odom_sample = None
        try:
            with patch.dict(sys.modules, {
                "geometry_msgs": geometry_msgs,
                "geometry_msgs.msg": geometry_msgs_msg,
                "nav_msgs": nav_msgs,
                "nav_msgs.msg": nav_msgs_msg,
            }):
                driver.publish_odom(obs1, timestamp=10.0)
                driver.publish_odom(obs2, timestamp=11.0)
                driver.publish_odom(obs2, timestamp=12.0)  # stationary tick
        finally:
            (
                driver.odom_publisher,
                driver.ground_truth_publisher,
                driver.odom_transform_broadcaster,
                driver.extrinsics_publisher,
                driver.camera_transform_broadcaster,
            ) = saved

        truth_msgs = [call.args[0] for call in truth_pub.publish.call_args_list]
        self.assertEqual(len(truth_msgs), 3)
        self.assertAlmostEqual(truth_msgs[0].pose.position.x, 12.5)
        self.assertAlmostEqual(truth_msgs[0].pose.position.y, 8.0)
        # Moving tick: vel_x is 2.0, world_x must stay 14.5!
        self.assertAlmostEqual(truth_msgs[1].pose.position.x, 14.5)
        self.assertAlmostEqual(truth_msgs[1].pose.position.y, 8.0)
        # Stationary tick: vel_x is 0.0, world_x must stay 14.5!
        self.assertAlmostEqual(truth_msgs[2].pose.position.x, 14.5)
        self.assertAlmostEqual(truth_msgs[2].pose.position.y, 8.0)

    def test_integrate_relative_odom_origin_and_deterministic_drift(self) -> None:
        """Spawn at origin, preserve exact displacement at zero drift, and seed drift."""
        driver.configure_odom_drift({"odom_relative_origin": True})
        self.assertEqual(driver._integrate_relative_odom(10.0, 20.0, 65.0, 0.5), (0.0, 0.0, 0.0, 0.0))
        x, y, z, yaw = driver._integrate_relative_odom(11.0, 20.0, 66.0, 0.5)
        self.assertAlmostEqual(x, math.cos(-0.5))
        self.assertAlmostEqual(y, math.sin(-0.5))
        self.assertAlmostEqual(z, 1.0)
        self.assertAlmostEqual(yaw, 0.0)

        # Seeded drift is repeatable and diverges from zero drift.
        def run_drifted() -> tuple[float, float, float, float]:
            driver.configure_odom_drift({
                "odom_relative_origin": True,
                "odom_linear_drift_rate": 0.1,
                "odom_yaw_drift_rad_per_m": 0.05,
                "odom_drift_seed": 7,
            })
            driver._integrate_relative_odom(0.0, 0.0, 64.0, 0.0)
            return driver._integrate_relative_odom(5.0, 0.0, 64.0, 0.0)

        first = run_drifted()
        second = run_drifted()
        self.assertEqual(first, second)
        self.assertNotEqual(first[0], 5.0)

        with self.assertRaises(ValueError):
            driver.configure_odom_drift({"odom_linear_drift_rate": -0.1})
        with self.assertRaises(ValueError):
            driver.configure_odom_drift({"odom_yaw_drift_rad_per_m": float("nan")})
        with self.assertRaises(ValueError):
            driver.configure_odom_drift({"odom_drift_seed": True})

    def test_world_aligned_capabilities_fail_closed_when_odom_relative_origin_enabled(self) -> None:
        """Reject direct odom->BlockPos capabilities while relative drifted odom is active."""
        driver.odom_relative_origin = True
        with self.assertRaises(ValueError):
            driver.aim_at_odom_point_mcp(driver.minecraft_mcp.AimAtOdomPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0, expected_block="minecraft:chest",
            ))
        with self.assertRaises(ValueError):
            driver.inspect_container_at_point_mcp(driver.minecraft_mcp.InspectContainerAtPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0,
            ))
        with self.assertRaises(ValueError):
            driver.withdraw_item_at_point_mcp(driver.minecraft_mcp.WithdrawItemAtPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0, item="minecraft:apple", count=1,
            ))
        with self.assertRaises(ValueError):
            driver.deposit_item_at_point_mcp(driver.minecraft_mcp.DepositItemAtPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0, item="minecraft:apple", count=1,
            ))
        with self.assertRaises(ValueError):
            driver.inspect_route_path_mcp(driver.minecraft_mcp.InspectRoutePath_Request(
                recovery_token="tok", navigation_x=[0.0], navigation_y=[0.0],
            ))
        with self.assertRaises(ValueError):
            driver.search_area_for_object_mcp(driver.minecraft_mcp.SearchAreaForObject_Request(
                points_xy=[0.0, 0.0, 4.0, 0.0, 4.0, 4.0],
                vertical_radius=2,
                target_labels=["minecraft:chest"],
                max_distance_m=10.0,
                timeout_s=2.0,
                max_results=5,
            ))

    def test_cmd_vel_switches_and_bridge_loop_timeout_stop(self) -> None:
        """Honor cmd_vel_auto_level_pitch and auto_step_jump, and stop on stale commands."""
        self.assertTrue(configured_bool({}, "cmd_vel_auto_level_pitch", "RBNX_MISSING_TEST", True))
        self.assertFalse(configured_bool({"cmd_vel_auto_level_pitch": "false"}, "cmd_vel_auto_level_pitch", "RBNX_MISSING_TEST", True))
        with self.assertRaises(ValueError):
            configured_bool({"auto_step_jump": "maybe"}, "auto_step_jump", "RBNX_MISSING_TEST", True)

        self.assertFalse(cmd_vel_payload(1.0, 0.0, 0.0, 0.25, auto_step=False)["auto_step_jump"])
        self.assertTrue(cmd_vel_payload(1.0, 0.0, 0.0, 0.25, auto_step=True)["auto_step_jump"])
        self.assertAlmostEqual(cmd_vel_level_pitch_delta_deg(math.radians(45.0)), -30.0)
        self.assertEqual(cmd_vel_level_pitch_delta_deg(math.radians(0.1)), 0.0)

        # Exercise worker loop: moving chunk respects switches, stale command emits stop.
        calls: list[dict] = []
        sent_stop = threading.Event()

        def fake_request(payload: dict) -> dict:
            calls.append(payload)
            if payload.get("cmd") == "stop" and len(calls) >= 2:
                sent_stop.set()
            return {"pitch": 0.5}

        driver.cmd_vel_auto_level_pitch = False
        driver.auto_step_jump = False
        driver.latest_observed_pitch_rad = 0.5
        driver.cmd_vel_timeout_sec = 0.08
        driver.cmd_vel_command_duration_sec = 0.05
        driver.cmd_vel_bridge_stop.clear()
        twist = SimpleNamespace(
            linear=SimpleNamespace(x=0.5, y=0.0, z=0.0),
            angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        )
        with patch.object(driver.client, "request", side_effect=fake_request):
            driver.receive_cmd_vel(twist)
            worker = threading.Thread(target=driver.cmd_vel_bridge_loop, daemon=True)
            worker.start()
            self.assertTrue(sent_stop.wait(timeout=2.0))
            driver.cmd_vel_bridge_stop.set()
            worker.join(timeout=2.0)

        self.assertFalse(worker.is_alive())
        move_calls = [c for c in calls if c.get("cmd") == "move"]
        self.assertTrue(move_calls)
        self.assertEqual(move_calls[0]["pitch_degrees"], 0.0)
        self.assertFalse(move_calls[0]["auto_step_jump"])
        self.assertEqual(calls[-1], {"cmd": "stop"})

    def test_at_point_capabilities_reject_invalid_inputs(self) -> None:
        """Reject non-finite coords, invalid item/count, and mismatched aim target."""
        for bad in (float("nan"), float("inf"), float("-inf")):
            with self.assertRaises(ValueError):
                driver._odom_point_to_block_pos(bad, 0.0, 64.0)
        with self.assertRaises(ValueError):
            driver.withdraw_item_at_point_mcp(driver.minecraft_mcp.WithdrawItemAtPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0, item="minecraft:apple", count=0,
            ))
        with self.assertRaises(ValueError):
            driver.deposit_item_at_point_mcp(driver.minecraft_mcp.DepositItemAtPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0, item="INVALID", count=1,
            ))
        with patch.object(
            driver.client,
            "request",
            return_value={
                "aimed": True,
                "actual_block": "minecraft:dirt",
                "hit_face": "north",
                "final_yaw_deg": 0.0,
                "final_pitch_deg": 0.0,
            },
        ):
            with self.assertRaises(RuntimeError):
                driver.aim_at_odom_point_mcp(driver.minecraft_mcp.AimAtOdomPoint_Request(
                    odom_x=1.0, odom_y=2.0, odom_z=64.0, expected_block="minecraft:chest",
                ))

    def test_aim_at_odom_point_validates_face_and_angles(self) -> None:
        """Share strict hit_face and yaw/pitch validation with aim_at_block_mcp."""
        req = driver.minecraft_mcp.AimAtOdomPoint_Request(
            odom_x=1.0, odom_y=2.0, odom_z=64.0, expected_block="minecraft:chest",
        )
        bad_responses = (
            {"aimed": True, "actual_block": "minecraft:chest", "hit_face": "diagonal", "final_yaw_deg": 0.0, "final_pitch_deg": 0.0},
            {"aimed": True, "actual_block": "minecraft:chest", "hit_face": "north", "final_yaw_deg": float("nan"), "final_pitch_deg": 0.0},
            {"aimed": True, "actual_block": "minecraft:chest", "hit_face": "north", "final_yaw_deg": 0.0, "final_pitch_deg": float("inf")},
            {"aimed": True, "actual_block": "minecraft:chest", "hit_face": "north", "final_yaw_deg": 0.0, "final_pitch_deg": 91.0},
            {"aimed": True, "actual_block": "minecraft:chest", "hit_face": "north", "final_yaw_deg": 0.0, "final_pitch_deg": -91.0},
            {"aimed": True, "actual_block": "minecraft:chest", "hit_face": "north", "final_yaw_deg": None, "final_pitch_deg": 0.0},
            {"aimed": True, "actual_block": "minecraft:chest", "hit_face": "north", "final_yaw_deg": "bad", "final_pitch_deg": 0.0},
        )
        for bad in bad_responses:
            with self.subTest(bad=bad), patch.object(driver.client, "request", return_value=bad):
                with self.assertRaises(RuntimeError):
                    driver.aim_at_odom_point_mcp(req)

    def test_world_enu_frame_distinguishes_relative_odom(self) -> None:
        """Label world-ENU payloads distinctly while odom_relative_origin is active."""
        obs = {
            "timestamp": "2026-12-23T00:00:00Z",
            "coordinateFrame": "minecraft_world",
            "dimension": "minecraft:overworld",
            "position": {"x": 2.0, "y": 64.0, "z": -3.0},
            "yaw": 0.0,
            "pitch": 0.0,
            "onGround": True,
            "health": 20.0,
            "food": 20,
            "gameMode": "survival",
            "semanticBlocks": [],
            "nearbyEntities": [],
        }

        class FakeOdometry:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.pose = SimpleNamespace(pose=SimpleNamespace(
                    position=vec(),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                ))
                self.twist = SimpleNamespace(twist=SimpleNamespace(linear=vec(), angular=vec()))

        class FakePoseStamped:
            def __init__(self) -> None:
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.pose = SimpleNamespace(
                    position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                )

        class FakeTransformStamped:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.transform = SimpleNamespace(
                    translation=vec(),
                    rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                )

        nav_msgs = ModuleType("nav_msgs")
        nav_msgs_msg = ModuleType("nav_msgs.msg")
        nav_msgs_msg.Odometry = FakeOdometry
        nav_msgs.msg = nav_msgs_msg
        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.TransformStamped = FakeTransformStamped
        geometry_msgs_msg.PoseStamped = FakePoseStamped
        geometry_msgs.msg = geometry_msgs_msg

        saved = (
            driver.odom_publisher,
            driver.ground_truth_publisher,
            driver.odom_transform_broadcaster,
            driver.extrinsics_publisher,
            driver.camera_transform_broadcaster,
        )
        try:
            for relative, expected_frame in ((False, driver.odom_frame_id), (True, driver.WORLD_ENU_FRAME_ID)):
                driver.odom_relative_origin = relative
                driver._odom_prev_world = None
                driver._odom_integrated = None
                driver.previous_odom_sample = None
                self.assertEqual(semantic_objects_payload(obs)["frame_id"], expected_frame)
                with patch.object(driver.client, "request", return_value=obs):
                    state = driver.get_state_mcp(driver.minecraft_mcp.GetState_Request())
                self.assertEqual(state.navigation_frame, expected_frame)
                odom_pub = SimpleNamespace(publish=Mock())
                truth_pub = SimpleNamespace(publish=Mock())
                driver.odom_publisher = odom_pub
                driver.ground_truth_publisher = truth_pub
                driver.odom_transform_broadcaster = SimpleNamespace(sendTransform=Mock())
                driver.extrinsics_publisher = None
                driver.camera_transform_broadcaster = None
                with patch.dict(sys.modules, {
                    "geometry_msgs": geometry_msgs,
                    "geometry_msgs.msg": geometry_msgs_msg,
                    "nav_msgs": nav_msgs,
                    "nav_msgs.msg": nav_msgs_msg,
                }):
                    driver.publish_odom(obs, timestamp=10.0)
                self.assertEqual(truth_pub.publish.call_args.args[0].header.frame_id, expected_frame)
                self.assertEqual(odom_pub.publish.call_args.args[0].header.frame_id, driver.odom_frame_id)
        finally:
            (
                driver.odom_publisher,
                driver.ground_truth_publisher,
                driver.odom_transform_broadcaster,
                driver.extrinsics_publisher,
                driver.camera_transform_broadcaster,
            ) = saved

    def test_container_count_bounds_match_java_int32_limit(self) -> None:
        """Keep deposit/withdraw count bounds aligned with Java Integer.MAX_VALUE."""
        max_i32 = 2_147_483_647
        target_id = semantic_target(1, 64, 2)
        withdraw_reply = {
            "transferred_count": max_i32,
            "player_count_before": 0,
            "player_count_after": max_i32,
            "container_count_before": max_i32,
            "container_count_after": 0,
        }
        deposit_reply = {
            "transferred_count": max_i32,
            "player_count_before": max_i32,
            "player_count_after": 0,
            "container_count_before": 0,
            "container_count_after": max_i32,
        }
        with patch.object(driver.client, "request", return_value=withdraw_reply):
            self.assertEqual(
                driver.withdraw_item_mcp(driver.minecraft_mcp.WithdrawItemV2_Request(
                    object_id=target_id, item="minecraft:apple", count=max_i32,
                )).transferred_count,
                max_i32,
            )
            self.assertEqual(
                driver.withdraw_item_at_point_mcp(driver.minecraft_mcp.WithdrawItemAtPoint_Request(
                    odom_x=1.0, odom_y=2.0, odom_z=64.0, item="minecraft:apple", count=max_i32,
                )).transferred_count,
                max_i32,
            )
        with patch.object(driver.client, "request", return_value=deposit_reply):
            self.assertEqual(
                driver.deposit_item_mcp(driver.minecraft_mcp.DepositItemV2_Request(
                    object_id=target_id, item="minecraft:apple", count=max_i32,
                )).transferred_count,
                max_i32,
            )
            self.assertEqual(
                driver.deposit_item_at_point_mcp(driver.minecraft_mcp.DepositItemAtPoint_Request(
                    odom_x=1.0, odom_y=2.0, odom_z=64.0, item="minecraft:apple", count=max_i32,
                )).transferred_count,
                max_i32,
            )
        for call in (
            lambda: driver.withdraw_item_mcp(driver.minecraft_mcp.WithdrawItemV2_Request(
                object_id=target_id, item="minecraft:apple", count=max_i32 + 1,
            )),
            lambda: driver.deposit_item_mcp(driver.minecraft_mcp.DepositItemV2_Request(
                object_id=target_id, item="minecraft:apple", count=max_i32 + 1,
            )),
            lambda: driver.withdraw_item_at_point_mcp(driver.minecraft_mcp.WithdrawItemAtPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0, item="minecraft:apple", count=max_i32 + 1,
            )),
            lambda: driver.deposit_item_at_point_mcp(driver.minecraft_mcp.DepositItemAtPoint_Request(
                odom_x=1.0, odom_y=2.0, odom_z=64.0, item="minecraft:apple", count=max_i32 + 1,
            )),
        ):
            with self.assertRaises(ValueError):
                call()

    def test_sim_time_configuration_is_explicit(self) -> None:
        """Do not accidentally enable the graph clock for arbitrary truthy values."""
        self.assertTrue(configured_use_sim_time({"use_sim_time": True}))
        self.assertTrue(configured_use_sim_time({"use_sim_time": "1"}))
        self.assertFalse(configured_use_sim_time({"use_sim_time": False}))
        self.assertFalse(configured_use_sim_time({}))
        with self.assertRaisesRegex(ValueError, "boolean"):
            configured_use_sim_time({"use_sim_time": "yes"})

    def test_simulation_capture_time_uses_integer_nanoseconds(self) -> None:
        """Use gameTime in sim mode and never fall back to a wall timestamp."""
        driver.use_sim_time = True
        self.assertEqual(observation_timestamp({"simTimeNanos": 12_350_000_000}), 12.35)
        with self.assertRaisesRegex(ValueError, "simTimeNanos"):
            observation_timestamp({"timestamp": "2023-11-14T22:13:20Z"})
        with self.assertRaisesRegex(ValueError, "simTimeNanos"):
            driver.capture_timestamp({"timestampMs": 1000})

    def test_sim_objects_keep_wall_clock_last_seen(self) -> None:
        """Object age remains Unix time while the message header uses simulation time."""
        observation = {
            "simTimeNanos": 12_350_000_000,
            "semanticBlocks": [{
                "id": "minecraft:overworld@4,64,3",
                "name": "minecraft:crafting_table",
                "position": {"x": 4, "y": 64, "z": 3},
                "lastSeen": "2023-11-14T22:13:19.000Z",
            }],
        }
        driver.use_sim_time = True
        payload = semantic_objects_payload(observation)
        self.assertEqual(payload["timestamp"], 12.35)
        self.assertEqual(payload["objects"][0]["last_seen_unix"], 1_699_999_999.0)

    def test_clock_sample_preserves_nanoseconds_and_rejects_regression(self) -> None:
        """Publish exact /clock fields without permitting time to move backwards."""
        class FakeClock:
            def __init__(self) -> None:
                self.clock = SimpleNamespace(sec=0, nanosec=0)

        rosgraph_msgs = ModuleType("rosgraph_msgs")
        rosgraph_msgs_msg = ModuleType("rosgraph_msgs.msg")
        rosgraph_msgs_msg.Clock = FakeClock
        rosgraph_msgs.msg = rosgraph_msgs_msg
        publisher = SimpleNamespace(publish=Mock())
        with (
            patch.dict(sys.modules, {
                "rosgraph_msgs": rosgraph_msgs,
                "rosgraph_msgs.msg": rosgraph_msgs_msg,
            }),
            patch.object(driver, "clock_publisher", publisher),
            patch.object(driver.client, "request", return_value={"simTimeNanos": 12_350_000_001}),
        ):
            self.assertEqual(driver.publish_clock_sample(12_350_000_000), 12_350_000_001)
            message = publisher.publish.call_args.args[0]
            self.assertEqual((message.clock.sec, message.clock.nanosec), (12, 350_000_001))
            with self.assertRaisesRegex(ValueError, "backwards"):
                driver.publish_clock_sample(12_350_000_002)

    def test_sim_camera_stream_publishes_one_tick_matched_rgbd_group(self) -> None:
        """Fetch RGB-D atomically and preserve one capture stamp through CameraInfo."""
        buffer = BytesIO()
        PILImage.new("RGB", (1, 1), (20, 40, 60)).save(buffer, format="JPEG")
        sample = {
            "renderedView": {
                "width": 1,
                "height": 1,
                "tickId": 247,
                "simTimeNanos": 12_350_000_000,
                "image": {
                    "dataUrl": "data:image/jpeg;base64,"
                    + base64.b64encode(buffer.getvalue()).decode("ascii"),
                },
            },
            "depthView": {
                "width": 1,
                "height": 1,
                "tickId": 247,
                "simTimeNanos": 12_350_000_000,
                "verticalFovDeg": 70.0,
                "image": {
                    "encoding": "32FC1",
                    "dataUrl": "data:application/octet-stream;base64,"
                    + base64.b64encode(b"\x00\x00\x80?").decode("ascii"),
                },
            },
        }
        published: list[object] = []

        def publish(_publisher, image, *, timestamp_ns: int | None = None) -> None:
            _ = timestamp_ns
            published.append(image)
            if len(published) == 2:
                driver.camera_stream_stop.set()

        driver.use_sim_time = True
        driver.camera_stream_stop.clear()
        try:
            with (
                patch.object(driver.client, "request", return_value=sample) as request,
                patch.object(driver, "publish_intrinsics") as intrinsics,
                patch.object(driver, "publish_ros_image", side_effect=publish),
            ):
                driver.camera_stream_loop()
        finally:
            driver.camera_stream_stop.clear()
        request.assert_called_once_with({"cmd": "rgbd_snapshot"})
        self.assertEqual(
            [(item.header.stamp.sec, item.header.stamp.nanosec) for item in published],
            [(12, 350_000_000), (12, 350_000_000)],
        )
        stamp = intrinsics.call_args.args[3]
        self.assertEqual((stamp.sec, stamp.nanosec), (12, 350_000_000))

    def test_sim_camera_stream_rejects_mismatched_rgbd_stamps(self) -> None:
        """Fail closed when RGB and depth simulation stamps disagree."""
        buffer = BytesIO()
        PILImage.new("RGB", (1, 1), (20, 40, 60)).save(buffer, format="JPEG")
        mismatched = {
            "renderedView": {
                "width": 1,
                "height": 1,
                "simTimeNanos": 12_350_000_000,
                "image": {
                    "dataUrl": "data:image/jpeg;base64,"
                    + base64.b64encode(buffer.getvalue()).decode("ascii"),
                },
            },
            "depthView": {
                "width": 1,
                "height": 1,
                "simTimeNanos": 12_400_000_000,
                "verticalFovDeg": 70.0,
                "image": {
                    "encoding": "32FC1",
                    "dataUrl": "data:application/octet-stream;base64,"
                    + base64.b64encode(b"\x00\x00\x80?").decode("ascii"),
                },
            },
        }
        driver.use_sim_time = True
        driver.camera_stream_stop.clear()
        logged: list[Exception] = []

        def stop_on_error(_stream: str, exc: Exception) -> None:
            logged.append(exc)
            driver.camera_stream_stop.set()

        try:
            with (
                patch.object(driver.client, "request", return_value=mismatched),
                patch.object(driver, "publish_ros_image") as publish_img,
                patch.object(driver, "log_stream_error", side_effect=stop_on_error),
            ):
                driver.camera_stream_loop()
        finally:
            driver.camera_stream_stop.clear()
        publish_img.assert_not_called()
        self.assertEqual(len(logged), 1)
        self.assertIn("differ", str(logged[0]))

    def test_publish_odom_uses_exact_sim_time_nanos(self) -> None:
        """Stamp Odometry and TF from exact integer simTimeNanos when use_sim_time is active."""
        class FakeOdometry:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.pose = SimpleNamespace(pose=SimpleNamespace(
                    position=vec(),
                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                ))
                self.twist = SimpleNamespace(twist=SimpleNamespace(linear=vec(), angular=vec()))

        class FakeTransformStamped:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.transform = SimpleNamespace(
                    translation=vec(),
                    rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
                )

        nav_msgs = ModuleType("nav_msgs")
        nav_msgs_msg = ModuleType("nav_msgs.msg")
        nav_msgs_msg.Odometry = FakeOdometry
        nav_msgs.msg = nav_msgs_msg
        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.TransformStamped = FakeTransformStamped
        geometry_msgs.msg = geometry_msgs_msg

        odom_pub = SimpleNamespace(publish=Mock())
        broadcaster = SimpleNamespace(sendTransform=Mock())
        saved = (
            driver.odom_publisher,
            driver.ground_truth_publisher,
            driver.odom_transform_broadcaster,
            driver.extrinsics_publisher,
            driver.camera_transform_broadcaster,
        )
        driver.use_sim_time = True
        driver.odom_publisher = odom_pub
        driver.ground_truth_publisher = None
        driver.odom_transform_broadcaster = broadcaster
        driver.extrinsics_publisher = None
        driver.camera_transform_broadcaster = None
        driver.previous_odom_sample = None
        obs = {
            "simTimeNanos": 12_350_000_007,
            "position": {"x": 1.0, "y": 64.0, "z": 2.0},
            "yaw": 0.0,
            "pitch": 0.0,
        }
        try:
            with patch.dict(sys.modules, {
                "geometry_msgs": geometry_msgs,
                "geometry_msgs.msg": geometry_msgs_msg,
                "nav_msgs": nav_msgs,
                "nav_msgs.msg": nav_msgs_msg,
            }):
                driver.publish_odom(obs, timestamp=12.35)
        finally:
            (
                driver.odom_publisher,
                driver.ground_truth_publisher,
                driver.odom_transform_broadcaster,
                driver.extrinsics_publisher,
                driver.camera_transform_broadcaster,
            ) = saved
        odom_msg = odom_pub.publish.call_args.args[0]
        tf_msg = broadcaster.sendTransform.call_args.args[0]
        self.assertEqual((odom_msg.header.stamp.sec, odom_msg.header.stamp.nanosec), (12, 350_000_007))
        self.assertEqual((tf_msg.header.stamp.sec, tf_msg.header.stamp.nanosec), (12, 350_000_007))

    def test_exact_sim_time_nanos_survives_float64_precision_limit(self) -> None:
        """Preserve 10**16 + 1 ns end-to-end without float64 rounding loss."""
        precise_ns = 10_000_000_000_000_001
        expected_stamp = divmod(precise_ns, 1_000_000_000)
        buffer = BytesIO()
        PILImage.new("RGB", (1, 1), (10, 20, 30)).save(buffer, format="JPEG")
        payload = {
            "renderedView": {
                "width": 1,
                "height": 1,
                "simTimeNanos": precise_ns,
                "image": {"dataUrl": "data:image/jpeg;base64," + base64.b64encode(buffer.getvalue()).decode("ascii")},
            },
            "depthView": {
                "width": 1,
                "height": 1,
                "simTimeNanos": precise_ns,
                "verticalFovDeg": 70.0,
                "image": {
                    "encoding": "32FC1",
                    "dataUrl": "data:application/octet-stream;base64," + base64.b64encode(b"\x00\x00\x80?").decode("ascii"),
                },
            },
        }
        driver.use_sim_time = True
        rgb = rendered_view_to_rgb_image(payload)
        depth = depth_view_to_image(payload)
        self.assertEqual((rgb.header.stamp.sec, rgb.header.stamp.nanosec), expected_stamp)
        self.assertEqual((depth.header.stamp.sec, depth.header.stamp.nanosec), expected_stamp)

        # Exact integer mismatch at 1 ns (identical in float64!) must be rejected.
        mismatched = {
            "renderedView": {**payload["renderedView"], "simTimeNanos": 10_000_000_000_000_000},
            "depthView": payload["depthView"],
        }
        logged: list[Exception] = []
        driver.camera_stream_stop.clear()
        with (
            patch.object(driver.client, "request", return_value=mismatched),
            patch.object(driver, "publish_ros_image") as publish_img,
            patch.object(driver, "log_stream_error", side_effect=lambda _s, e: (logged.append(e), driver.camera_stream_stop.set())),
        ):
            driver.camera_stream_loop()
        driver.camera_stream_stop.clear()
        publish_img.assert_not_called()
        self.assertIn("differ", str(logged[0]))

        # publish_odom + extrinsics TF preserve exact 10**16 + 1 ns and fail closed when missing.
        class FakeOdometry:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.pose = SimpleNamespace(pose=SimpleNamespace(position=vec(), orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0)))
                self.twist = SimpleNamespace(twist=SimpleNamespace(linear=vec(), angular=vec()))

        class FakePoseStamped:
            def __init__(self) -> None:
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.pose = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0), orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0))

        class FakeTransformStamped:
            def __init__(self) -> None:
                vec = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.child_frame_id = ""
                self.transform = SimpleNamespace(translation=vec(), rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0))

        nav_msgs = ModuleType("nav_msgs")
        nav_msgs_msg = ModuleType("nav_msgs.msg")
        nav_msgs_msg.Odometry = FakeOdometry
        nav_msgs.msg = nav_msgs_msg
        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.TransformStamped = FakeTransformStamped
        geometry_msgs_msg.PoseStamped = FakePoseStamped
        geometry_msgs.msg = geometry_msgs_msg

        odom_pub = SimpleNamespace(publish=Mock())
        truth_pub = SimpleNamespace(publish=Mock())
        ext_pub = SimpleNamespace(publish=Mock())
        odom_tf = SimpleNamespace(sendTransform=Mock())
        cam_tf = SimpleNamespace(sendTransform=Mock())
        saved = (driver.odom_publisher, driver.ground_truth_publisher, driver.odom_transform_broadcaster, driver.extrinsics_publisher, driver.camera_transform_broadcaster)
        driver.odom_publisher = odom_pub
        driver.ground_truth_publisher = truth_pub
        driver.odom_transform_broadcaster = odom_tf
        driver.extrinsics_publisher = ext_pub
        driver.camera_transform_broadcaster = cam_tf
        try:
            with patch.dict(sys.modules, {
                "geometry_msgs": geometry_msgs, "geometry_msgs.msg": geometry_msgs_msg,
                "nav_msgs": nav_msgs, "nav_msgs.msg": nav_msgs_msg,
            }):
                driver.publish_odom({"simTimeNanos": precise_ns, "position": {"x": 1.0, "y": 64.0, "z": 2.0}, "yaw": 0.0, "pitch": 0.2})
                ext_msg = ext_pub.publish.call_args.args[0]
                truth_msg = truth_pub.publish.call_args.args[0]
                self.assertEqual((ext_msg.header.stamp.sec, ext_msg.header.stamp.nanosec), expected_stamp)
                self.assertEqual((truth_msg.header.stamp.sec, truth_msg.header.stamp.nanosec), expected_stamp)
                with self.assertRaisesRegex(ValueError, "simTimeNanos"):
                    driver.publish_odom({"position": {"x": 1.0, "y": 64.0, "z": 2.0}, "yaw": 0.0, "pitch": 0.2})
                with self.assertRaisesRegex(ValueError, "timestamp_ns"):
                    driver.publish_extrinsics(0.2)
        finally:
            driver.odom_publisher, driver.ground_truth_publisher, driver.odom_transform_broadcaster, driver.extrinsics_publisher, driver.camera_transform_broadcaster = saved

    def test_sim_camera_stream_prevalidates_intrinsics_before_publishing_rgb(self) -> None:
        """Never publish RGB when depth intrinsics are invalid (preserves atomic RGB-D pairing)."""
        buffer = BytesIO()
        PILImage.new("RGB", (1, 1), (10, 20, 30)).save(buffer, format="JPEG")
        bad_fov = {
            "renderedView": {
                "width": 1,
                "height": 1,
                "simTimeNanos": 12_350_000_000,
                "image": {"dataUrl": "data:image/jpeg;base64," + base64.b64encode(buffer.getvalue()).decode("ascii")},
            },
            "depthView": {
                "width": 1,
                "height": 1,
                "simTimeNanos": 12_350_000_000,
                "verticalFovDeg": 0.0,
                "image": {
                    "encoding": "32FC1",
                    "dataUrl": "data:application/octet-stream;base64," + base64.b64encode(b"\x00\x00\x80?").decode("ascii"),
                },
            },
        }
        driver.use_sim_time = True
        driver.camera_stream_stop.clear()
        logged: list[Exception] = []
        with (
            patch.object(driver.client, "request", return_value=bad_fov),
            patch.object(driver, "publish_ros_image") as publish_img,
            patch.object(driver, "publish_intrinsics") as publish_info,
            patch.object(driver, "log_stream_error", side_effect=lambda _s, e: (logged.append(e), driver.camera_stream_stop.set())),
        ):
            driver.camera_stream_loop()
        driver.camera_stream_stop.clear()
        publish_img.assert_not_called()
        publish_info.assert_not_called()
        self.assertTrue(logged)

    def test_lifecycle_stops_clock_last_and_reports_rollback_timeout(self) -> None:
        """Stop camera, lidar, rtk, and chassis before /clock, and report rollback timeout on failure."""
        order: list[str] = []
        with (
            patch.object(driver, "stop_camera_stream", side_effect=lambda: (order.append("camera"), True)[1]),
            patch.object(driver, "stop_lidar_stream", side_effect=lambda: (order.append("lidar"), True)[1]),
            patch.object(driver, "stop_rtk_stream", side_effect=lambda: (order.append("rtk"), True)[1]),
            patch.object(driver, "deactivate_chassis", side_effect=lambda: (order.append("chassis_deactivate"), driver.Ok())[1]),
            patch.object(driver, "shutdown_chassis", side_effect=lambda: (order.append("chassis_shutdown"), driver.Ok())[1]),
            patch.object(driver, "stop_clock_stream", side_effect=lambda: (order.append("clock"), True)[1]),
        ):
            self.assertIsInstance(driver.deactivate_camera(), driver.Ok)
            self.assertEqual(order, ["camera", "lidar", "rtk", "chassis_deactivate", "clock"])
            order.clear()
            self.assertIsInstance(driver.shutdown_camera(), driver.Ok)
            self.assertEqual(order, ["camera", "lidar", "rtk", "chassis_shutdown", "clock"])

        saved = (driver.rgb_publisher, driver.depth_publisher, driver.extrinsics_publisher, driver.intrinsics_publisher, driver.lidar_publisher, driver.clock_publisher)
        driver.rgb_publisher = driver.depth_publisher = driver.extrinsics_publisher = driver.intrinsics_publisher = driver.lidar_publisher = driver.clock_publisher = object()
        driver.use_sim_time = True
        try:
            with (
                patch.object(driver, "start_clock_stream"),
                patch.object(driver, "activate_chassis", return_value=driver.Err("chassis failed")),
                patch.object(driver, "stop_clock_stream", return_value=False),
            ):
                res = driver.activate_camera()
            self.assertIsInstance(res, driver.Err)
            self.assertIn("chassis failed", res.message)
            self.assertIn("clock worker rollback timed out", res.message)
        finally:
            driver.rgb_publisher, driver.depth_publisher, driver.extrinsics_publisher, driver.intrinsics_publisher, driver.lidar_publisher, driver.clock_publisher = saved

    def test_rtk_configuration_validates_bounds_and_types(self) -> None:
        """Use generic minecraft_rtk default and fail closed on invalid RTK config values."""
        enabled, topic, status_topic, frame_id, hz, max_range, noise = driver.configured_rtk({})
        self.assertFalse(enabled)
        self.assertEqual(topic, "/minecraft/gnss/rtk_fix")
        self.assertEqual(status_topic, "/minecraft/gnss/rtk_status")
        self.assertEqual(frame_id, "minecraft_rtk")
        self.assertEqual(hz, 5.0)
        self.assertEqual(max_range, 256.0)
        self.assertTrue(noise)
        for bad in (
            {"rtk_enabled": "yes"},
            {"rtk_topic": "no-slash"},
            {"rtk_status_topic": 123},
            {"rtk_frame_id": "  "},
            {"rtk_stream_hz": True},
            {"rtk_stream_hz": 0.1},
            {"rtk_stream_hz": float("nan")},
            {"rtk_max_range_m": None},
            {"rtk_max_range_m": 5000.0},
            {"rtk_noise_enabled": 1},
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                driver.configured_rtk(bad)

    def test_publish_rtk_fix_preserves_exact_sim_time_nanos_and_fails_closed(self) -> None:
        """Preserve 10**16+1 ns sim timestamps and reject missing simTimeNanos or non-finite poses."""
        class FakePoseWithCovarianceStamped:
            def __init__(self) -> None:
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.pose = SimpleNamespace(
                    pose=SimpleNamespace(
                        position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                    ),
                    covariance=[],
                )

        class FakeString:
            def __init__(self, data: str = "") -> None:
                self.data = data

        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.PoseWithCovarianceStamped = FakePoseWithCovarianceStamped
        geometry_msgs.msg = geometry_msgs_msg
        std_msgs = ModuleType("std_msgs")
        std_msgs_msg = ModuleType("std_msgs.msg")
        std_msgs_msg.String = FakeString
        std_msgs.msg = std_msgs_msg

        fix_pub = SimpleNamespace(publish=Mock())
        status_pub = SimpleNamespace(publish=Mock())
        driver.rtk_fix_publisher = fix_pub
        driver.rtk_status_publisher = status_pub
        driver.rtk_frame_id = "minecraft_rtk"
        driver.use_sim_time = True
        precise_ns = 10_000_000_000_000_001
        valid_result = {
            "simTimeNanos": precise_ns,
            "rtkFix": {
                "valid": True,
                "fix_type": "RTK_FIXED",
                "fix_code": 4,
                "east": 12.5,
                "north": -3.25,
                "up": 64.0,
                "yaw": 0.5,
                "sigma_xy": 0.05,
                "sigma_z": 0.10,
                "sky_visibility": 0.9,
                "num_sats": 16,
                "base_id": "rtk_1",
                "base_distance_m": 15.0,
                "station_count": 1,
                "timestamp": 100.0,
            },
        }
        with patch.dict(sys.modules, {
            "geometry_msgs": geometry_msgs,
            "geometry_msgs.msg": geometry_msgs_msg,
            "std_msgs": std_msgs,
            "std_msgs.msg": std_msgs_msg,
        }):
            driver.publish_rtk_fix(valid_result)
            msg = fix_pub.publish.call_args.args[0]
            self.assertEqual((msg.header.stamp.sec, msg.header.stamp.nanosec), divmod(precise_ns, 1_000_000_000))
            self.assertEqual(msg.header.frame_id, "minecraft_rtk")
            self.assertAlmostEqual(msg.pose.covariance[0], 0.0025)
            status_payload = json.loads(status_pub.publish.call_args.args[0].data)
            self.assertEqual(status_payload["sim_time_nanos"], precise_ns)
            self.assertEqual(status_payload["frame_id"], "minecraft_rtk")

            fix_pub.publish.reset_mock()
            status_pub.publish.reset_mock()
            driver.publish_rtk_fix({"simTimeNanos": precise_ns, "rtkFix": {"valid": False, "fix_type": "NO_FIX"}})
            fix_pub.publish.assert_not_called()
            status_pub.publish.assert_called_once()

            with self.assertRaisesRegex(ValueError, "simTimeNanos"):
                driver.publish_rtk_fix({"rtkFix": valid_result["rtkFix"]})
            with self.assertRaisesRegex(ValueError, "must be finite"):
                driver.publish_rtk_fix({
                    "simTimeNanos": precise_ns,
                    "rtkFix": {**valid_result["rtkFix"], "east": float("nan")},
                })

    def test_lidar_scan_normalizes_no_return_and_preserves_angles(self) -> None:
        """Convert JSON null to the standard positive-infinity LaserScan return."""
        result = {
            "lidarScan": {
                "timestampMs": 1_750_000_000_250,
                "angleMin": -math.pi,
                "angleMax": -math.pi + 15 * math.pi / 8,
                "angleIncrement": math.pi / 8,
                "rangeMin": 0.05,
                "rangeMax": 16.0,
                "ranges": [None, 2.5] + [4.0] * 14,
            },
        }
        scan = lidar_scan_values(result)
        self.assertTrue(math.isinf(scan["ranges"][0]))
        self.assertEqual(scan["ranges"][1], 2.5)
        self.assertAlmostEqual(scan["timestamp"], 1_750_000_000.25)
        self.assertAlmostEqual(scan["angle_increment"], math.pi / 8)

    def test_lidar_scan_rejects_inconsistent_angular_metadata(self) -> None:
        """Do not publish a scan whose declared angles disagree with its samples."""
        result = {
            "lidarScan": {
                "timestampMs": 1_750_000_000_250,
                "angleMin": -math.pi,
                "angleMax": math.pi,
                "angleIncrement": math.pi / 8,
                "rangeMin": 0.05,
                "rangeMax": 16.0,
                "ranges": [None] * 16,
            },
        }
        with self.assertRaisesRegex(ValueError, "angular metadata"):
            lidar_scan_values(result)

    def test_lidar_configuration_is_bounded(self) -> None:
        """Reject scan settings that can overload the client thread or accept bools."""
        self.assertEqual(configured_lidar_ray_count({"lidar_ray_count": 180}), 180)
        self.assertEqual(configured_lidar_range({"lidar_range_max": 16}), 16.0)
        with self.assertRaisesRegex(ValueError, "16 through 1440"):
            configured_lidar_ray_count({"lidar_ray_count": 8})
        with self.assertRaisesRegex(ValueError, "16 through 1440"):
            configured_lidar_ray_count({"lidar_ray_count": True})
        with self.assertRaisesRegex(ValueError, "integer from 16 through 1440"):
            configured_lidar_ray_count({"lidar_ray_count": 16.9})
        with self.assertRaisesRegex(ValueError, "integer from 16 through 1440"):
            configured_lidar_ray_count({"lidar_ray_count": "16.9"})
        with self.assertRaisesRegex(ValueError, "integer from 16 through 1440"):
            configured_lidar_ray_count({"lidar_ray_count": None})
        with self.assertRaisesRegex(ValueError, "1 through 64"):
            configured_lidar_range({"lidar_range_max": float("inf")})
        with self.assertRaisesRegex(ValueError, "1 through 64"):
            configured_lidar_range({"lidar_range_max": True})
        with self.assertRaisesRegex(ValueError, "1 through 64"):
            configured_lidar_range({"lidar_range_max": None})
        with self.assertRaisesRegex(ValueError, "1 through 64"):
            configured_lidar_range({"lidar_range_max": "abc"})

    def test_lidar_rings_configuration_is_bounded(self) -> None:
        """Validate named ring heights without changing the single-scan path."""
        self.assertEqual(configured_lidar_rings({}), ())
        self.assertEqual(configured_lidar_rings({"lidar_rings": None}), ())
        rings = configured_lidar_rings({
            "lidar_rings": [
                {"name": "low", "height_m": 0.6},
                {"name": "high", "height_m": 1.5},
            ],
        })
        self.assertEqual(rings, (
            {"name": "low", "height_m": 0.6},
            {"name": "high", "height_m": 1.5},
        ))
        with self.assertRaisesRegex(ValueError, "at most 4"):
            configured_lidar_rings({"lidar_rings": [{"name": f"r{i}", "height_m": 0.5} for i in range(5)]})
        with self.assertRaisesRegex(ValueError, "unique"):
            configured_lidar_rings({"lidar_rings": [{"name": "low", "height_m": 0.6}, {"name": "low", "height_m": 1.2}]})
        with self.assertRaisesRegex(ValueError, "non-empty"):
            configured_lidar_rings({"lidar_rings": [{"name": " ", "height_m": 0.6}]})
        with self.assertRaisesRegex(ValueError, r"within \[0, 3\]"):
            configured_lidar_rings({"lidar_rings": [{"name": "low", "height_m": 3.5}]})
        with self.assertRaisesRegex(ValueError, "must be a finite number"):
            configured_lidar_rings({"lidar_rings": [{"name": "low", "height_m": True}]})
        with self.assertRaisesRegex(ValueError, "must be a non-empty string"):
            configured_lidar_rings({"lidar_rings": [{"name": 123, "height_m": 0.6}]})
        with self.assertRaisesRegex(ValueError, "must be a finite number"):
            configured_lidar_rings({"lidar_rings": [{"name": "low", "height_m": None}]})

    def test_lidar_ring_entries_require_body_height(self) -> None:
        """Reject ring responses without a finite body-relative z."""
        ring = {
            "name": "low",
            "z": -1.02,
            "timestampMs": 1_750_000_000_250,
            "angleMin": 0.0,
            "angleMax": 15 * math.pi / 16,
            "angleIncrement": math.pi / 16,
            "rangeMin": 0.05,
            "rangeMax": 32.0,
            "ranges": [None] * 16,
        }
        entries = lidar_ring_entries({"lidarRings": [ring]})
        self.assertEqual(len(entries), 1)
        self.assertEqual(entries[0]["name"], "low")
        self.assertEqual(entries[0]["z"], -1.02)
        self.assertTrue(math.isinf(entries[0]["values"]["ranges"][0]))
        with self.assertRaisesRegex(ValueError, "missing lidarRings"):
            lidar_ring_entries({"lidarScan": ring})
        without_z = {key: value for key, value in ring.items() if key != "z"}
        with self.assertRaisesRegex(ValueError, "missing z"):
            lidar_ring_entries({"lidarRings": [without_z]})
        with self.assertRaisesRegex(ValueError, "z must be finite"):
            lidar_ring_entries({"lidarRings": [{**ring, "z": float("nan")}]})
        with self.assertRaisesRegex(ValueError, "timestamps do not match"):
            lidar_ring_entries({"lidarRings": [
                ring,
                {**ring, "name": "high", "timestampMs": 1_750_000_000_251},
            ]})
        sim_ring = {
            key: value for key, value in ring.items() if key != "timestampMs"
        }
        saved_sim = driver.use_sim_time
        try:
            driver.use_sim_time = True
            with self.assertRaisesRegex(ValueError, "timestamps do not match"):
                lidar_ring_entries({"lidarRings": [
                    {**sim_ring, "simTimeNanos": 10_000_000_000_000_001},
                    {**sim_ring, "name": "high", "simTimeNanos": 10_000_000_000_000_002},
                ]})
            with self.assertRaisesRegex(ValueError, "simTimeNanos"):
                lidar_ring_entries({"lidarRings": [
                    {**sim_ring, "simTimeNanos": 10_000_000_000_000_001},
                    {**ring, "name": "high"},
                ]})
        finally:
            driver.use_sim_time = saved_sim

    def test_publish_lidar_rings_scans_and_exact_sim_time_nanos(self) -> None:
        """Pack PointCloud2, publish low/high LaserScans, and preserve 10**16+1 ns stamps."""
        class FakePointField:
            FLOAT32 = 7

            def __init__(self, **kwargs: object) -> None:
                self.__dict__.update(kwargs)

        class FakePointCloud2:
            def __init__(self) -> None:
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.height = 0
                self.width = 0
                self.fields: list[FakePointField] = []
                self.is_bigendian = True
                self.point_step = 0
                self.row_step = 0
                self.is_dense = True
                self.data = b""

        class FakeLaserScan:
            def __init__(self) -> None:
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
                self.angle_min = 0.0
                self.angle_max = 0.0
                self.angle_increment = 0.0
                self.time_increment = 0.0
                self.scan_time = 0.0
                self.range_min = 0.0
                self.range_max = 0.0
                self.ranges: list[float] = []

        sensor_msgs = ModuleType("sensor_msgs")
        sensor_msgs_msg = ModuleType("sensor_msgs.msg")
        sensor_msgs_msg.PointCloud2 = FakePointCloud2
        sensor_msgs_msg.PointField = FakePointField
        sensor_msgs_msg.LaserScan = FakeLaserScan
        sensor_msgs.msg = sensor_msgs_msg

        cloud_pub = SimpleNamespace(publish=Mock())
        scan_pub = SimpleNamespace(publish=Mock())
        low_pub = SimpleNamespace(publish=Mock())
        high_pub = SimpleNamespace(publish=Mock())
        driver.lidar_rings_publisher = cloud_pub
        driver.lidar_publisher = scan_pub
        driver.lidar_low_publisher = low_pub
        driver.lidar_high_publisher = high_pub
        precise_ns = 10_000_000_000_000_001
        expected_stamp = divmod(precise_ns, 1_000_000_000)

        def ring(name: str, z: float) -> dict:
            ranges = [None] * 16
            ranges[0] = 2.0
            ranges[4] = 2.0
            return {
                "name": name,
                "z": z,
                "simTimeNanos": precise_ns,
                "angleMin": 0.0,
                "angleMax": 15 * math.pi / 16,
                "angleIncrement": math.pi / 16,
                "rangeMin": 0.05,
                "rangeMax": 32.0,
                "ranges": ranges,
            }

        payload = {
            "lidarScan": ring("merged", 0.0),
            "lidarRings": [ring("low", -1.02), ring("high", -0.12), ring("mid", -0.5)],
        }
        driver.use_sim_time = True
        with patch.dict(sys.modules, {"sensor_msgs": sensor_msgs, "sensor_msgs.msg": sensor_msgs_msg}):
            driver.publish_lidar_scan(payload)
            driver.publish_lidar_rings(payload)
            driver.publish_lidar_ring_scans(payload)

        scan_msg = scan_pub.publish.call_args.args[0]
        cloud_msg = cloud_pub.publish.call_args.args[0]
        low_msg = low_pub.publish.call_args.args[0]
        high_msg = high_pub.publish.call_args.args[0]
        for msg in (scan_msg, cloud_msg, low_msg, high_msg):
            self.assertEqual((msg.header.stamp.sec, msg.header.stamp.nanosec), expected_stamp)
            self.assertEqual(msg.header.frame_id, driver.lidar_frame_id)
        self.assertEqual((cloud_msg.height, cloud_msg.width), (1, 6))
        self.assertEqual([f.name for f in cloud_msg.fields], ["x", "y", "z"])
        self.assertEqual((cloud_msg.point_step, cloud_msg.row_step), (12, 72))
        points = [struct.unpack_from("<fff", cloud_msg.data, off) for off in range(0, len(cloud_msg.data), 12)]
        self.assertAlmostEqual(points[0][0], 2.0)
        self.assertAlmostEqual(points[0][2], -1.02)
        self.assertAlmostEqual(points[1][0], math.sqrt(2.0))
        self.assertAlmostEqual(points[1][1], math.sqrt(2.0))
        self.assertAlmostEqual(points[2][2], -0.12)
        self.assertAlmostEqual(points[4][2], -0.5)

    def test_configure_odom_drift_owned_solely_by_initialize_chassis(self) -> None:
        """Avoid resetting drift/RNG twice when initialize_camera delegates to initialize_chassis."""
        geometry_msgs = ModuleType("geometry_msgs")
        geometry_msgs_msg = ModuleType("geometry_msgs.msg")
        geometry_msgs_msg.PoseWithCovarianceStamped = type("FakePoseWithCovarianceStamped", (), {})
        geometry_msgs_msg.TransformStamped = type("FakeTransformStamped", (), {})
        geometry_msgs.msg = geometry_msgs_msg
        sensor_msgs = ModuleType("sensor_msgs")
        sensor_msgs_msg = ModuleType("sensor_msgs.msg")
        sensor_msgs_msg.CameraInfo = type("FakeCameraInfo", (), {})
        sensor_msgs_msg.Image = type("FakeImage", (), {})
        sensor_msgs_msg.LaserScan = type("FakeLaserScan", (), {})
        sensor_msgs_msg.PointCloud2 = type("FakePointCloud2", (), {})
        sensor_msgs.msg = sensor_msgs_msg
        std_msgs = ModuleType("std_msgs")
        std_msgs_msg = ModuleType("std_msgs.msg")
        std_msgs_msg.String = type("FakeString", (), {})
        std_msgs.msg = std_msgs_msg
        tf2_ros = ModuleType("tf2_ros")
        tf2_ros.TransformBroadcaster = Mock(return_value=object())
        saved = (
            driver.rgb_publisher,
            driver.depth_publisher,
            driver.extrinsics_publisher,
            driver.intrinsics_publisher,
            driver.objects_publisher,
            driver.lidar_publisher,
            driver.camera_transform_broadcaster,
        )
        driver.rgb_publisher = None
        driver.depth_publisher = None
        driver.extrinsics_publisher = None
        driver.intrinsics_publisher = None
        driver.objects_publisher = None
        driver.lidar_publisher = None
        driver.camera_transform_broadcaster = None
        try:
            with patch.dict(sys.modules, {
                "geometry_msgs": geometry_msgs,
                "geometry_msgs.msg": geometry_msgs_msg,
                "sensor_msgs": sensor_msgs,
                "sensor_msgs.msg": sensor_msgs_msg,
                "std_msgs": std_msgs,
                "std_msgs.msg": std_msgs_msg,
                "tf2_ros": tf2_ros,
            }), patch.object(
                driver, "init_mod", return_value=driver.Ok(),
            ), patch.object(
                driver.RosBackend, "get", return_value=SimpleNamespace(node=object()),
            ), patch.object(
                driver.minecraft_camera, "create_publisher", return_value=object(),
            ), patch.object(
                driver, "configure_odom_drift",
            ) as configure_drift, patch.object(
                driver, "initialize_chassis", return_value=driver.Ok(),
            ) as init_chassis:
                result = driver.initialize_camera({})
            self.assertIsInstance(result, driver.Ok)
            configure_drift.assert_not_called()
            init_chassis.assert_called_once_with({})
        finally:
            (
                driver.rgb_publisher,
                driver.depth_publisher,
                driver.extrinsics_publisher,
                driver.intrinsics_publisher,
                driver.objects_publisher,
                driver.lidar_publisher,
                driver.camera_transform_broadcaster,
            ) = saved

if __name__ == "__main__":
    unittest.main()
