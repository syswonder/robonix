import base64
import zlib
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest

PKG=Path(__file__).resolve().parents[1]
ROOT = PKG.parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from deployment_packages import package_path

def detector_path():
    return package_path(dict(name="object_detect_for_arm", url="remote"), ROOT)
sys.path.insert(0,str(PKG))
from orbbec_usb.controller import Controller,DEFAULTS,camera_key
from fake_worker import metadata


class CameraTests(unittest.TestCase):
    def test_typed_capture_roundtrip_into_detector(self):
        import asyncio
        from unittest.mock import Mock, patch
        sys.path[:0] = [str(PKG/'rbnx-build/codegen/proto_gen'),
                       str(PKG/'rbnx-build/codegen/robonix_mcp_types'),
                       str(detector_path())]
        from orbbec_usb import driver
        from camera_mcp import Capture_Request
        from rbnx_object_detect_for_arm.vision import Camera
        c = self.camera(rgbd_enabled=True)
        c.start()
        with patch.object(driver, 'controller', c):
            data = asyncio.run(driver.capture(Capture_Request(require_depth=True))).to_dict()
        self.assertTrue(data['ok'], data['message'])
        self.assertTrue(data['depth_valid'])
        self.assertEqual(data["images"]["rgb"]["encoding"], "bgr8")
        self.assertEqual(len(base64.b64decode(data["images"]["rgb"]["data"])), 80*60*3)
        self.assertEqual(data["images"]["rgb"]["header"], data["images"]["depth"]["header"])
        self.assertGreaterEqual(data["timestamp_uncertainty_s"], 0)
        client = Mock(camera_protocol='standard')
        client.call.return_value = data
        cal = dict(camera_key=data['calibration_revision'], image_size=[80,60],
                   intrinsics=metadata(c.config)['K'])
        observed = Camera({'camera_max_frame_age_s': 3.0}, client).capture(cal, True)
        self.assertEqual(observed['image'].shape, (60,80,3))
        self.assertIn('rgbd', observed)
        data["images"]["depth"]["header"]["frame_id"] = "another_camera"
        with self.assertRaisesRegex(ValueError, "FRAME_MISMATCH"):
            Camera({"camera_max_frame_age_s": 3.0}, client).capture(cal, True)

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.controllers=[]

    def tearDown(self):
        for c in self.controllers:c.close()
        self.temp.cleanup()

    def camera(self,mode='normal',**config):
        c=DEFAULTS|dict(color_width=80,color_height=60,startup_timeout_s=2.)|config
        command=[sys.executable,str(PKG/'tests/fake_worker.py'),'--config-json',json.dumps(c),'--mode',mode]
        controller=Controller(c,self.temp.name,command=command)
        self.controllers.append(controller)
        return controller

    def test_snapshot_grpc_uses_existing_image_without_capture(self):
        import grpc
        from concurrent.futures import ThreadPoolExecutor
        from unittest.mock import Mock, patch
        sys.path[:0] = [str(PKG/'rbnx-build/codegen/proto_gen'),
                        str(PKG/'rbnx-build/codegen/robonix_mcp_types'),
                        str(detector_path())]
        from orbbec_usb import driver
        from robonix_api.lifecycle import resolve_servicer, bind_user_handler
        from rbnx_object_detect_for_arm.wire import AtlasClient
        from rbnx_object_detect_for_arm.vision import Camera
        import robonix_contracts_pb2_grpc as api
        server = grpc.server(ThreadPoolExecutor(max_workers=2))
        cls, method, add, _ = resolve_servicer("robonix/primitive/camera/snapshot", api)
        add(bind_user_handler(cls, method, driver.rgb_snapshot)(), server)
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        self.addCleanup(lambda: server.stop(0).wait())
        c = self.camera()
        c.start()
        source = AtlasClient(Mock(id="detector"), {"camera": "scene_camera"})
        source.camera_protocol = "snapshot_grpc"
        source.optical_frame_id = "camera_color_optical_frame"
        source.camera_revision = camera_key(metadata(c.config))
        calibration = dict(camera_key=source.camera_revision, image_size=[80,60])
        with patch.object(driver, 'controller', c), patch("rbnx_object_detect_for_arm.wire.ATLAS") as atlas:
            edge = atlas.connect_capability.return_value
            edge.endpoint = f"127.0.0.1:{port}"
            camera = Camera({"camera_max_frame_age_s": 3.0}, source)
            self.assertEqual(camera.capture(calibration)["image"].shape, (60,80,3))
            with self.assertRaisesRegex(ValueError, "RGB-D"):
                camera.capture(calibration, True)
            edge.close.assert_called_once()

    def test_real_pipe_snapshot_metadata_and_graceful_release(self):
        c=self.camera();c.start()
        self.assertTrue(c.state()['connected'])
        frame=c.snapshot()
        self.assertEqual(frame['camera_key'],camera_key(metadata(c.config)))
        self.assertTrue(base64.b64decode(frame['jpeg_base64']).startswith(b'\xff\xd8'))
        self.assertEqual(c.camera_info()['metadata']['width'],80)
        self.assertFalse(c.camera_info()['depth_enabled'])
        process=c.process
        c.close();c.close()
        self.assertEqual(process.returncode,0)
        self.assertFalse(c.state()['connected'])
        with self.assertRaises(RuntimeError):c.snapshot()
        c.start();self.assertTrue(c.state()['connected'])

    def test_pin_calibration_and_serial_before_activation_succeeds(self):
        for config in (dict(expected_camera_key='wrong'),dict(serial_number='wrong')):
            c=self.camera(**config)
            with self.assertRaisesRegex(RuntimeError,'differ|serial mismatch'):c.start()
            self.assertIsNone(c.process)

    def test_rgbd_pipe_returns_same_frame_intrinsics_and_metric_depth(self):
        c = self.camera(rgbd_enabled=True)
        c.start()
        frame = c.rgbd_snapshot()
        depth = frame['depth']
        self.assertEqual(depth['frame_id'], frame['frame_id'])
        self.assertEqual(depth['captured_at_unix_s'], frame['captured_at_unix_s'])
        self.assertEqual(depth['unit'], 'm')
        self.assertEqual(len(zlib.decompress(base64.b64decode(depth['data']))), 80*60*4)
        self.assertEqual(frame['intrinsics'], metadata(c.config)['K'])
        self.assertNotIn('rgbd', frame['metadata'])
        self.assertTrue(c.camera_info()['depth_enabled'])

    def test_rgb_only_and_missing_depth_cannot_return_rgbd(self):
        c = self.camera()
        c.start()
        with self.assertRaisesRegex(RuntimeError, 'MISSING_CAPABILITY'):
            c.rgbd_snapshot()
        c = self.camera('missing_depth', rgbd_enabled=True)
        with self.assertRaisesRegex(RuntimeError, 'did not provide depth'):
            c.start()

    def test_wrong_image_mode_jpeg_or_length_never_activates(self):
        for mode in ('wrong_size','raw','bad_jpeg','bad_length','error'):
            with self.subTest(mode=mode):
                c=self.camera(mode)
                with self.assertRaises(RuntimeError):c.start()
                self.assertFalse(c.state()['connected'])

    def test_stale_frame_refused_even_if_process_alive(self):
        c=self.camera('once',max_frame_age_s=.1);c.start();time.sleep(.15)
        self.assertFalse(c.state()['connected'])
        with self.assertRaisesRegex(RuntimeError,'stale'):c.snapshot()

    def test_no_frame_startup_timeout_cleans_up_worker(self):
        c=self.camera('silent',startup_timeout_s=.2)
        with self.assertRaises(TimeoutError):c.start()
        self.assertIsNone(c.process)

    def test_exited_worker_does_not_serve_cached_frame(self):
        c=self.camera('exit')
        try:c.start()
        except RuntimeError:return
        c.process.wait(timeout=2)
        deadline=time.monotonic()+2
        while c.state()['connected'] and time.monotonic()<deadline:time.sleep(.01)
        self.assertFalse(c.state()['connected'])

    def test_cross_clock_mapping_preserves_source_and_capture_freshness(self):
        c=self.camera('clock_skew');c.start();frame=c.snapshot()
        self.assertGreater(time.time()-frame['source_captured_at_unix_s'],29)
        self.assertLess(abs(time.time()-frame['captured_at_unix_s']),.5)
        self.assertLess(frame['timestamp_uncertainty_s'],.1)
        self.assertIsNotNone(c.state()['clock_sync'])

    def test_real_old_capture_rejected_despite_new_pipe_receipt(self):
        c=self.camera('old_capture')
        with self.assertRaisesRegex(RuntimeError,'stale'):c.start()

    def test_delayed_clock_reply_cannot_refresh_clock_mapping(self):
        from unittest.mock import patch
        c=self.camera()
        c.clock_pending={'test':1.}
        with patch('orbbec_usb.controller.time.monotonic',return_value=1.5):
            c._clock_reply({'clock_pong':'test','worker_monotonic_s':20.})
        self.assertIsNone(c.clock_sample)

    def test_expired_clock_mapping_cannot_publish_fresh_looking_frame(self):
        c=self.camera()
        c.clock_sample=dict(offset_s=0.,uncertainty_s=.01,sampled_monotonic=time.monotonic()-10)
        c._publish(metadata(c.config)|dict(captured_at=time.time(),capture_monotonic_s=time.monotonic()),
                   b'\xff\xd8test\xff\xd9')
        self.assertIsNone(c.latest)

    def test_rgbd_uses_same_mapped_clock_as_color(self):
        c=self.camera('clock_skew',rgbd_enabled=True);c.start()
        frame=c.rgbd_snapshot()
        self.assertGreater(time.time()-frame['source_captured_at_unix_s'],29)
        self.assertLess(abs(time.time()-frame['depth']['captured_at_unix_s']),.5)
        self.assertEqual(frame['depth']['captured_at_unix_s'],frame['captured_at_unix_s'])

    def test_invalid_config_rejected_without_starting_worker(self):
        for config in (dict(backend='http'),dict(color_width=True),dict(max_frame_age_s=float('nan')),
                       dict(color_format='INVALID'),dict(publish_fps=0),dict(serial_number=1),dict(unknown=1)):
            with self.assertRaises(ValueError):Controller(config,self.temp.name)


if __name__=='__main__':unittest.main()
