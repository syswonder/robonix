"""Checkpoint preview is independent of stale live grid/pose and needs consent."""
import io,json,threading,unittest,urllib.request
from http.server import ThreadingHTTPServer
from unittest.mock import Mock,patch
from PIL import Image
from mapping_rbnx import map_ops,webui
from test_checkpoint_restore_confirmation import preview_grid


class CheckpointRestoreHttpTests(unittest.TestCase):
    def setUp(self):
        from test_checkpoint_restore_confirmation import RestoreConfirmationTests
        self.f=RestoreConfirmationTests();self.f.setUp();self.addCleanup(self.f.doCleanups)
        stack=self.f.stack
        stack.enter_context(patch.object(webui,'_ensure_subscriptions'))
        stack.enter_context(patch.object(webui,'_webui_node',None))
        stack.enter_context(patch.object(webui,'_latest',{'grid':preview_grid(2,2)}))
        stack.enter_context(patch.object(map_ops,'get_mode_impl',return_value={'mode':'localization'}))
        self.f.session.status.return_value={'state':'idle','error':''}
        self.pose=stack.enter_context(patch.object(webui,'_live_pose_xytheta',return_value=(99.,99.,1.)))
        self.server=ThreadingHTTPServer(('127.0.0.1',0),webui._Handler)
        threading.Thread(target=self.server.serve_forever,daemon=True).start()
        self.addCleanup(self.server.server_close);self.addCleanup(self.server.shutdown)
        self.url=f'http://127.0.0.1:{self.server.server_port}'

    def get(self,path):
        with urllib.request.urlopen(self.url+path,timeout=3) as r:return r.read()

    def post(self,path,body):
        request=urllib.request.Request(self.url+path,data=json.dumps(body).encode(),headers={'Content-Type':'application/json'})
        with urllib.request.urlopen(request,timeout=3) as r:return json.load(r)

    def restore(self):return self.post('/api/checkpoints/restore',{'session_id':'a'*32,'checkpoint_id':'b'*32})

    def test_live_review_requires_explicit_confirmation_and_mapping(self):
        path = "/api/mapping/review/confirm"
        body = dict(session_id="session", token="event", confirmed=True)
        self.assertFalse(self.post(path, body)["ok"])
        self.f.live["mode"] = "mapping"
        self.assertFalse(self.post(path, dict(body, confirmed="true"))["ok"])
        self.f.session.resume_review.assert_not_called()
        before = dict(self.f.live)
        self.f.session.resume_review.return_value = {"ok": True, "detail": "accepted"}
        self.assertTrue(self.post(path, body)["ok"])
        self.f.session.resume_review.assert_called_once_with("session", "event")
        self.assertEqual(before, self.f.live)
        self.f.ops.stop_engine.assert_not_called()

    def test_restore_shows_checkpoint_grid_without_old_pose_or_live_scan_overlay(self):
        self.assertTrue(self.restore()['ok'])
        for _ in range(2):
            state=json.loads(self.get('/api/state'))
            self.assertEqual((state['width'],state['height']),(4,3))
            self.assertEqual(state['checkpoint_restore']['state'],'waiting_for_position')
            self.assertNotIn('pose',state)
            self.assertEqual(state['localization']['phase'],'waiting_for_position')
        self.pose.assert_not_called();self.f.flow.start.assert_not_called()
        image=Image.open(io.BytesIO(self.get('/api/map.png')))
        self.assertEqual(image.size,(16,12))
        scan=json.loads(self.get('/api/range'))['scan']
        self.assertEqual(scan['pts'],[])
        self.assertIn('not verified',scan['why'])

    def test_confirm_post_requires_real_boolean_and_matching_restore_token(self):
        token=self.restore()['checkpoint_restore']['token']
        for body in [{'token':token},{'token':token,'position_confirmed':'true'},{'token':'old','position_confirmed':True}]:
            self.assertFalse(self.post('/api/checkpoints/restore/confirm',body)['ok'])
        self.f.flow.start.assert_not_called()
        with patch.object(map_ops,'_LocalizationBackend'):
            out=self.post('/api/checkpoints/restore/confirm',{'token':token,'position_confirmed':True})
        self.assertTrue(out['ok']);self.assertTrue(out['relocalizing'])
        self.f.flow.start.assert_called_once()

    def test_completed_restore_does_not_reuse_a_pose_from_before_confirmation(self):
        token=self.restore()['checkpoint_restore']['token']
        with patch.object(map_ops,'_LocalizationBackend'):
            self.assertTrue(map_ops.confirm_checkpoint_restore_impl(token,True)['ok'])
        self.f.live['mode']='mapping'
        confirmed=map_ops.checkpoint_restore_status_impl()['confirmed_at']
        webui._latest['pose_at']=confirmed-1.
        with patch.object(map_ops,'get_mode_impl',return_value={'mode':'mapping'}):
            self.assertNotIn('pose',json.loads(self.get('/api/state')))
            self.pose.assert_not_called()
            webui._latest['pose_at']=confirmed+1.
            self.pose.return_value=(.1,.2,.3)
            self.assertEqual(json.loads(self.get('/api/state'))['pose']['x'],.1)

    def test_checkpoint_scope_is_forwarded_by_http(self):
        with patch.object(map_ops,'list_checkpoints_impl',return_value={'ok':True,'checkpoints':[]}) as listing:
            self.get('/api/checkpoints')
            listing.assert_called_with('current')
            self.get('/api/checkpoints?scope=parent')
            listing.assert_called_with('parent')
            self.get('/api/checkpoints?scope=all')
            listing.assert_called_with('all')

    def test_local_rebuild_http_forwards_exact_polygon(self):
        polygon=[[0,0],[2,0],[0,2]]
        with patch.object(map_ops,'prepare_local_rebuild_impl',return_value={'ok':True,'detail':'prepared','temporary':True,'preparation_id':'token'}) as prepare:
            self.assertTrue(self.post('/api/mapping/local_update',{'base_map_id':'base','polygon':polygon})['ok'])
            prepare.assert_called_once_with('base',None,polygon=polygon)

    def test_local_rebuild_start_http_requires_explicit_placement_and_preparation(self):
        with patch.object(map_ops,'start_local_rebuild_impl',return_value={'ok':True}) as start, patch.object(map_ops,'start_mapping_impl') as ordinary:
            self.post('/api/mapping/start',{'preparation_id':'token','position_confirmed':True})
            start.assert_called_once_with('token',True);ordinary.assert_not_called()
            start.reset_mock()
            out=self.post('/api/mapping/start',{'preparation_id':'token','base_map_id':'other','position_confirmed':True})
            self.assertFalse(out['ok']);start.assert_not_called();ordinary.assert_not_called()

    def test_local_rebuild_http_rejects_self_intersection(self):
        import urllib.error
        with self.assertRaises(urllib.error.HTTPError) as caught:
            self.post('/api/mapping/local_update',{'base_map_id':'base','map_id':'branch','polygon':[[0,0],[2,2],[0,2],[2,0]]})
        self.assertEqual(caught.exception.code,400)
        self.assertIn('self-intersect',json.load(caught.exception)['detail'])
