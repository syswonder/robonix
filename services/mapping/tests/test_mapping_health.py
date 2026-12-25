"""Protection notices must explain frozen mapping without changing control."""
import copy
import unittest
from unittest.mock import patch
from mapping_rbnx.mapping_health import ScanTelemetry, mapping_health
from mapping_rbnx import webui


class MappingHealthTests(unittest.TestCase):
    def setUp(self):
        self.session = dict(state='mapping', started_at=0., error='')
        self.gate = dict(started_at=0., bootstrap_state='ready', last_input_at=99.,
                         last_forwarded_at=99., dropped_nonplanar_scans=0,
                         dropped_missing_tf_scans=0)

    def health(self, session=None, gate=None, received_at=100.):
        return mapping_health(self.session if session is None else session,
                              self.gate if gate is None else gate, received_at, now=100.)

    def test_runtime_guard_remains_red_after_lifecycle_changed_to_localization(self):
        s = dict(state='suspect', error='mapping correction exceeds review threshold (0.75 m, 0 deg)')
        h = self.health(s)
        self.assertEqual((h['level'], h['code']), ('error', 'protection_triggered'))
        self.assertIn('0.75 m', h['detail'])
        self.assertIn('not resume automatically', h['action'])

    def test_review_never_masks_scan_loss(self):
        s = dict(state="suspect", review_pending=True, error="jump", started_at=0.)
        self.assertEqual(self.health(s)["code"], "pose_review")
        self.gate["last_input_at"] = 0.
        self.assertEqual(self.health(s)["code"], "scan_missing")
        self.assertEqual(self.health(s, received_at=0.)["code"], "status_unavailable")
        self.gate["last_input_at"] = 99.
        s.update(review_blocker="Missing odometry")
        self.assertIn("odometry", self.health(s)["detail"])

    def test_height_rejections_explain_frozen_mapping_and_counter(self):
        self.gate.update(last_forwarded_at=0., last_rejection='laser height changed 0.326 m',
                         dropped_nonplanar_scans=719)
        h = self.health()
        self.assertEqual(h['code'], 'scans_blocked')
        self.assertEqual(h['cause'], 'height')
        self.assertIn('0.326', h['detail'])
        self.assertIn('719', h['detail'])
        self.assertIn('does not mean the map is still updating', h['action'])

    def test_successful_checkpoint_does_not_hide_blocked_scans(self):
        self.session['last_checkpoint'] = {'graph': {'nodes': 1}}
        self.gate['last_forwarded_at'] = 0.
        self.assertEqual(self.health()['code'], 'scans_blocked')

    def test_current_forwarding_clears_old_rejection_despite_nonzero_cumulative_count(self):
        self.gate.update(dropped_nonplanar_scans=719, last_rejection='laser height changed 0.326 m')
        self.assertEqual(self.health()['level'], 'ok')

    def test_missing_tf_is_distinct_from_missing_raw_scan(self):
        self.gate.update(last_forwarded_at=0., last_rejection='TF unavailable at the scan timestamp after 0.5 s', dropped_missing_tf_scans=55)
        h = self.health()
        self.assertEqual(h['code'], 'scans_blocked')
        self.assertEqual(h['cause'], 'tf')
        self.assertIn('55', h['detail'])
        self.gate['last_input_at'] = 0.
        self.assertEqual(self.health()['code'], 'scan_missing')

    def test_fatal_gate_state_and_bootstrap_waiting_have_different_severity(self):
        self.gate['bootstrap_state'] = 'failed: scan buffer exceeded'
        self.assertEqual(self.health()['level'], 'error')
        self.gate['bootstrap_state'] = 'priming'
        self.assertEqual(self.health()['level'], 'info')

    def test_startup_does_not_immediately_raise_stale_data_alarm(self):
        self.session['started_at'] = 99.
        h = mapping_health(self.session, None, now=100.)
        self.assertEqual(h['level'], 'info')
        self.gate.update(started_at=99., last_input_at=None, last_forwarded_at=None)
        self.assertEqual(self.health()['level'], 'ok')

    def test_missing_or_stale_telemetry_cannot_report_mapping_healthy(self):
        self.assertEqual(mapping_health(self.session, None, now=100.)['code'], 'status_unavailable')
        self.assertEqual(self.health(received_at=90.)['code'], 'status_unavailable')

    def test_checkpoint_error_is_not_described_as_robot_or_slam_stopping(self):
        self.session['error'] = 'serialize_map timed out'
        h = self.health()
        self.assertEqual(h['code'], 'checkpoint_error')
        self.assertIn('may still be continuing', h['action'])

    def test_inactive_session_has_no_scan_timeout_and_classification_is_readonly(self):
        before = copy.deepcopy((self.session, self.gate))
        self.health()
        self.assertEqual((self.session, self.gate), before)
        self.assertEqual(self.health(dict(state='idle'))['code'], 'inactive')

    def test_telemetry_tracks_forward_and_rejection_separately(self):
        t = ScanTelemetry(now=1.)
        with patch('mapping_rbnx.mapping_health.time.time', return_value=2.):t.input()
        with patch('mapping_rbnx.mapping_health.time.time', return_value=3.):t.reject('tilted')
        self.assertIsNone(t.snapshot()['last_forwarded_at'])
        with patch('mapping_rbnx.mapping_health.time.time', return_value=4.):t.forward()
        self.assertEqual(t.snapshot()['last_forwarded_at'], 4.)
        self.assertEqual(t.snapshot()['last_rejection'], 'tilted')

    def test_log_records_transition_once_and_recovery_without_commands(self):
        warnings = dict(level='warning', code='scans_blocked', title='Scans blocked', detail='height', cause='height')
        recovered = dict(level='ok', code='healthy', title='')
        with patch.object(webui, '_mapping_notice_signature', None), patch.object(webui, '_mapping_health', side_effect=[warnings, warnings, recovered]), patch.object(webui, '_log_add') as log, patch.object(webui.map_ops, 'relocalize_impl') as control:
            for _ in range(3):webui._record_mapping_health()
            self.assertEqual(log.call_count, 2)
            self.assertIn('recovered', log.call_args.args[1])
            control.assert_not_called()

    def test_live_scan_without_map_tf_is_not_silently_healthy(self):
        latest = {'scan_gate': self.gate, 'scan_gate_at':100., 'scan':{'frame':'base_link'}}
        with patch.object(webui.map_ops,'active_algo',return_value='slam_toolbox'), patch.object(webui,'_latest',latest), patch.object(webui,'_webui_node',object()), patch.object(webui,'_frame_to_map',return_value=None), patch('mapping_rbnx.mapping_health.time.time',return_value=100.):
            h = webui._mapping_health(self.session)
        self.assertEqual(h['code'], 'map_tf_unavailable')
        self.assertIn('Scans are still being sent', h['detail'])

    def test_rtabmap_never_initializes_or_checks_slam_session_for_notices(self):
        with patch.object(webui.map_ops, 'active_algo', return_value='rtabmap'), patch.object(webui.map_ops, '_slam_session') as session:
            self.assertEqual(webui._mapping_health()['code'], 'unsupported')
            session.assert_not_called()
