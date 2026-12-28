"""Real HTTP responses keep protection visible even after mode withdrawal."""
import json
import threading
import unittest
import urllib.request
from contextlib import ExitStack
from http.server import ThreadingHTTPServer
from unittest.mock import patch
from mapping_rbnx import webui


class MappingHealthHttpTests(unittest.TestCase):
    def test_state_reports_guard_withdrawal_and_filtering_without_side_effects(self):
        server = ThreadingHTTPServer(('127.0.0.1', 0), webui._Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        with ExitStack() as stack:
            stack.enter_context(patch.object(webui, '_ensure_subscriptions'))
            stack.enter_context(patch.object(webui, '_localization_state', return_value={}))
            stack.enter_context(patch.object(webui, '_localization_trust', return_value={}))
            stack.enter_context(patch.object(webui, '_live_pose_xytheta', return_value=None))
            stack.enter_context(patch.object(webui, '_webui_node', None))
            stack.enter_context(patch.object(webui.map_ops, 'active_algo', return_value='slam_toolbox'))
            stack.enter_context(patch.object(webui.map_ops, 'get_mode_impl', return_value={'mode':'localization'}))
            stack.enter_context(patch.object(webui.lifecycle, 'current', return_value={'mode':'localization'}))
            session = stack.enter_context(patch.object(webui.map_ops, 'mapping_status_impl'))
            command = stack.enter_context(patch.object(webui.map_ops, 'relocalize_impl'))
            gate = {'started_at':0., 'bootstrap_state':'ready', 'last_input_at':99.,
                    'last_forwarded_at':0., 'last_rejection':'laser plane tilted 8.0 deg',
                    'dropped_nonplanar_scans':90}
            stack.enter_context(patch.object(webui, '_latest', {'grid':None, 'scan_gate':gate, 'scan_gate_at':100.}))
            stack.enter_context(patch('mapping_rbnx.mapping_health.time.time', return_value=100.))
            for state, expected in [('suspect','protection_triggered'),('mapping','scans_blocked')]:
                session.return_value = {'state':state, 'started_at':0., 'error':'odometry reset' if state=='suspect' else ''}
                with urllib.request.urlopen(f'http://127.0.0.1:{server.server_port}/api/state',timeout=3) as r:
                    result=json.load(r)
                self.assertEqual(result['mode'],'localization')
                self.assertEqual(result['mapping_health']['code'],expected)
                self.assertTrue(result['mapping_health']['title'])
            command.assert_not_called()
