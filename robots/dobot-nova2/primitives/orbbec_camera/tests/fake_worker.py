"""Deterministic SDK pipe fixture; no USB or network access."""
import argparse
import base64
import json
import os
import struct
import sys
import threading
import time
import zlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
try:
    from orbbec_usb.worker import serve_parent_clock
except ModuleNotFoundError:
    from worker import serve_parent_clock

import cv2
import numpy as np


def metadata(c):
    return dict(backend='orbbec',device='fixture',serial='fixture',width=c['color_width'],height=c['color_height'],
                format='OBFormat.MJPG',processing='undistorted_color_same_K_v1',
                K=[[600.,0.,400.],[0.,600.,300.],[0.,0.,1.]],D=[0.]*8)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--config-json',required=True)
    p.add_argument('--mode',default='normal')
    a = p.parse_args()
    c = json.loads(a.config_json)
    stopped = threading.Event()
    send = serve_parent_clock(sys.stdout.buffer, stopped, threading.RLock())
    image = np.zeros((c['color_height'],c['color_width'],3),np.uint8)
    jpeg = cv2.imencode('.jpg',image)[1].tobytes()
    m = metadata(c)
    if a.mode=='wrong_size':m['width']+=1
    if a.mode=='raw':m['processing']='raw_color_v1'
    if a.mode=='bad_jpeg':jpeg=b'not a jpeg'
    if a.mode=='error':m={'error':'fixture device unplugged'}
    if a.mode=='bad_length':
        sys.stdout.buffer.write(b'NCAM'+struct.pack('<II',999999,0));sys.stdout.buffer.flush()
        return
    while not stopped.is_set():
        if a.mode!='silent':
            meta = m | dict(captured_at=time.time())
            if a.mode in ('clock_skew','old_capture'):
                meta['captured_at'] -= 30
                meta['capture_monotonic_s'] = time.monotonic() - (10 if a.mode=='old_capture' else 0)
            if c.get('rgbd_enabled') and a.mode != 'missing_depth':
                depth = np.full((c['color_height'], c['color_width']), .75, '<f4')
                meta['rgbd'] = dict(encoding='zlib-f32le',
                                   data=base64.b64encode(zlib.compress(depth.tobytes())).decode(),
                                   unit='m', aligned_to='color', captured_at_unix_s=meta['captured_at'])
            send(meta,jpeg);sys.stdout.buffer.flush()
        if a.mode in ('once','exit'):
            if a.mode=='exit':return
            stopped.wait()
            return
        stopped.wait(.05)


if __name__=='__main__':main()
