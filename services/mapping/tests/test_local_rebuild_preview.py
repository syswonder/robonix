"""Read-only preview of the private cleared working map, never the source map."""
import hashlib
import io
import json
from pathlib import Path
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from unittest.mock import patch
import unittest
from PIL import Image
from mapping_rbnx import map_ops, webui


class LocalPreviewTests(unittest.TestCase):
    def setUp(self):
        from test_checkpoint_restore_confirmation import RestoreConfirmationTests
        self.f=RestoreConfirmationTests();self.f.setUp();self.addCleanup(self.f.doCleanups)
        self.working=Path(self.f.tmp.name)/'private-working';self.working.mkdir()
        Image.new('L',(4,3),205).save(self.working/'occupancy.pgm')
        Image.new('L',(4,3),205).save(self.working/'occupancy.png')
        (self.working/'occupancy.yaml').write_text('image: occupancy.pgm\nresolution: 0.05\norigin: [-2,-1,0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        self.record={'source':str(self.working),'generation':7,'started':False}
        self.f.stack.enter_context(patch.object(map_ops,'_LOCAL_REBUILD_PREPARATIONS',{'token':self.record}))

    def test_directory_requires_current_unstarted_preparation(self):
        self.assertEqual(map_ops.local_rebuild_preview_directory('token'),self.working)
        for token in ('','../private-working','missing',None):
            with self.assertRaises(ValueError):map_ops.local_rebuild_preview_directory(token)
        self.record['started']=True
        with self.assertRaises(ValueError):map_ops.local_rebuild_preview_directory('token')
        self.record['started']=False;self.f.live['generation']=8
        with self.assertRaises(ValueError):map_ops.local_rebuild_preview_directory('token')


class LocalPreviewHttpTests(LocalPreviewTests):
    def setUp(self):
        super().setUp()
        self.server=ThreadingHTTPServer(('127.0.0.1',0),webui._Handler)
        threading.Thread(target=self.server.serve_forever,daemon=True).start()
        self.addCleanup(self.server.server_close);self.addCleanup(self.server.shutdown)
        self.url=f'http://127.0.0.1:{self.server.server_port}/api/mapping/local_update/preview?preparation_id='

    def test_metadata_and_actual_cleared_pixels_are_read_only(self):
        sha=lambda:{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in self.working.iterdir()}
        before=sha()
        with urllib.request.urlopen(self.url+'token',timeout=3) as response:meta=json.load(response)
        self.assertEqual(meta['origin'],[-2,-1,0]);self.assertEqual(meta['width'],4)
        self.assertEqual(meta['preview'],'prepared')
        with urllib.request.urlopen(self.url+'token&image=1',timeout=3) as response:
            image=Image.open(io.BytesIO(response.read()))
            self.assertEqual(image.getpixel((1,1)),205)
        self.assertEqual(sha(),before)
        self.assertFalse((self.working/'.grid-edits').exists())
        self.f.ops.stop_engine.assert_not_called();self.f.ops.snapshot.assert_not_called()

    def test_unknown_stale_and_started_tokens_do_not_expose_pixels(self):
        for token in ('missing','../private-working'):
            with self.assertRaises(urllib.error.HTTPError) as result:urllib.request.urlopen(self.url+token,timeout=3)
            self.assertEqual(result.exception.code,400)
        self.record['started']=True
        with self.assertRaises(urllib.error.HTTPError):urllib.request.urlopen(self.url+'token&image=1',timeout=3)
