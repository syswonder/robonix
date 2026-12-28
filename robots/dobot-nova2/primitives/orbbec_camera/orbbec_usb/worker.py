"""SDK worker: private stdin lifetime, framed JPEG/metadata on stdout."""
from __future__ import annotations

import argparse
import base64
import json
import os
import struct
import sys
import threading
import time
import zlib

import cv2
import numpy as np


def frames(c, stopped):
    from pyorbbecsdk import Context, Pipeline, Config, OBSensorType, OBFormat
    context = Context()
    devices = context.query_devices()
    if c['serial_number']:
        device = devices.get_device_by_serial_number(c['serial_number'])
    else:
        if devices.get_count() != 1:
            raise RuntimeError('Expected exactly one camera; configure serial_number')
        device = devices.get_device_by_index(0)
    info = device.get_device_info()
    pipeline = Pipeline(device)
    profiles = pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
    profile = profiles.get_video_stream_profile(c['color_width'], c['color_height'],
                                              getattr(OBFormat, c['color_format']), c['color_fps'])
    config = Config()
    config.enable_stream(profile)
    align = None
    if c.get('rgbd_enabled', False):
        from pyorbbecsdk import AlignFilter, OBStreamType
        depths = pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
        depth_profile = depths.get_video_stream_profile(c['depth_width'], c['depth_height'],
                                                        OBFormat.Y16, c['depth_fps'])
        config.enable_stream(depth_profile)
        align = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)
    # Require real intrinsics; never silently substitute raw/another projection.
    intrinsic, dist = profile.get_intrinsic(), profile.get_distortion()
    matrix = np.array([[intrinsic.fx, 0, intrinsic.cx], [0, intrinsic.fy, intrinsic.cy], [0, 0, 1.]], float)
    distortion = np.array([getattr(dist, k, 0.) for k in ('k1','k2','p1','p2','k3','k4','k5','k6')], float)
    if not np.isfinite(matrix).all() or not np.isfinite(distortion).all() or intrinsic.fx <= 0 or intrinsic.fy <= 0:
        raise RuntimeError('Invalid color intrinsics')
    meta = dict(backend='orbbec', device=info.get_name(), serial=info.get_serial_number(),
                processing='undistorted_color_same_K_v1', K=matrix.tolist(), D=distortion.tolist(),fps=profile.get_fps())
    pipeline.start(config)
    previous = 0.
    try:
        if align is not None:
            pipeline.enable_frame_sync()
        while not stopped.is_set():
            bundle = pipeline.wait_for_frames(1000)
            if bundle and align is not None:
                aligned = align.process(bundle)
                bundle = aligned.as_frame_set() if aligned else None
            frame = bundle.get_color_frame() if bundle else None
            if frame is None or time.monotonic()-previous < 1/c['publish_fps']:
                continue
            width, height, fmt = frame.get_width(), frame.get_height(), frame.get_format()
            data = np.frombuffer(frame.get_data(), dtype=np.uint8)
            if fmt == OBFormat.RGB:
                image = cv2.cvtColor(data.reshape(height,width,3), cv2.COLOR_RGB2BGR)
            elif fmt == OBFormat.BGR:
                image = data.reshape(height,width,3)
            elif fmt == OBFormat.MJPG:
                image = cv2.imdecode(data, cv2.IMREAD_COLOR)
            elif fmt == OBFormat.YUYV:
                image = cv2.cvtColor(data.reshape(height,width,2), cv2.COLOR_YUV2BGR_YUY2)
            else:
                raise RuntimeError('Unsupported color format: '+str(fmt))
            if image is None or [width,height] != [c['color_width'],c['color_height']]:
                raise RuntimeError('Unexpected color image size')
            image = cv2.undistort(image, matrix, distortion)
            frame_meta = meta | dict(width=width, height=height, format=str(fmt), captured_at=time.time(),
                                    capture_monotonic_s=time.monotonic())
            if align is not None:
                depth_frame = bundle.get_depth_frame()
                if depth_frame is None:
                    continue
                depth_delta_s = (depth_frame.get_timestamp_us()-frame.get_timestamp_us())/1_000_000
                if abs(depth_delta_s) > c['rgbd_max_skew_s']:
                    continue
                if (depth_frame.get_width(), depth_frame.get_height()) != (width, height):
                    raise RuntimeError('Aligned depth dimensions do not match color')
                depth = np.frombuffer(depth_frame.get_data(), dtype=np.uint16).reshape(height, width)
                depth = depth.astype(np.float32) * (depth_frame.get_depth_scale() / 1000)
                # Apply the exact same undistortion map to registered depth,
                # preserving holes with nearest-neighbor sampling.
                maps = cv2.initUndistortRectifyMap(matrix, distortion, None, matrix, (width, height), cv2.CV_32FC1)
                depth = cv2.remap(depth, *maps, interpolation=cv2.INTER_NEAREST, borderValue=0)
                frame_meta['rgbd'] = dict(data=base64.b64encode(zlib.compress(depth.astype('<f4').tobytes())).decode('ascii'),
                                          encoding='zlib-f32le', unit='m', aligned_to='color',
                                          captured_at_unix_s=frame_meta['captured_at']+depth_delta_s)
            ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY,c['jpeg_quality']])
            if not ok:
                raise RuntimeError('JPEG encode failed')
            yield frame_meta, jpeg.tobytes()
            previous = time.monotonic()
    finally:
        pipeline.stop()


def serve_parent_clock(output, stopped, lock):
    """Return monotonic clock samples over the existing duplex lifetime pipe."""
    def send(meta, jpeg=b''):
        with lock:
            header = json.dumps(meta, ensure_ascii=False).encode()
            output.write(b'NCAM'+struct.pack('<II',len(header),len(jpeg))+header+jpeg)
    def listen():
        pending = b''
        try:
            while not stopped.is_set():
                chunk = os.read(sys.stdin.fileno(), 4096)
                if not chunk:break
                pending += chunk
                while b'\n' in pending:
                    line, pending = pending.split(b'\n', 1)
                    request = json.loads(line)
                    if 'clock_ping' in request:
                        with lock:
                            send({'clock_pong': request['clock_ping'], 'worker_monotonic_s': time.monotonic()})
                if len(pending)>4096:break
        except (OSError, ValueError):
            pass
        finally:
            stopped.set()
    threading.Thread(target=listen, daemon=True).start()
    return send


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config-json', required=True)
    c = json.loads(parser.parse_args().config_json)
    if os.name == 'nt':
        import msvcrt
        for stream in (sys.stdin, sys.stdout):
            msvcrt.setmode(stream.fileno(), os.O_BINARY)
    output = os.fdopen(os.dup(sys.stdout.fileno()), 'wb', buffering=0)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    sys.stdout = sys.stderr  # SDK diagnostics must not corrupt the binary pipe.
    stopped = threading.Event()
    send = serve_parent_clock(output, stopped, threading.RLock())
    try:
        for meta, jpeg in frames(c, stopped):
            send(meta,jpeg)
    except Exception as error:
        send(dict(error=str(error)))
        raise
    finally:
        output.close()


if __name__ == '__main__':
    main()
