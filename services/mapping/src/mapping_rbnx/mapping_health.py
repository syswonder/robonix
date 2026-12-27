# SPDX-License-Identifier: MulanPSL-2.0
"""Read-only mapping diagnostics. No engine, localization or motion commands."""
import time


class ScanTelemetry:
    def __init__(self, now=None):
        self.started_at = time.time() if now is None else now
        self.last_input_at = self.last_forwarded_at = None
        self.received = self.forwarded = 0
        self.last_rejection = ""
        self.last_rejection_at = None
        self.bootstrap_state = "waiting"

    def input(self):
        self.last_input_at = time.time()
        self.received += 1

    def forward(self):
        self.last_forwarded_at = time.time()
        self.forwarded += 1

    def reject(self, reason):
        self.last_rejection = str(reason)
        self.last_rejection_at = time.time()

    def snapshot(self):
        return dict(started_at=self.started_at, last_input_at=self.last_input_at,
                    last_forwarded_at=self.last_forwarded_at, received=self.received,
                    forwarded=self.forwarded, last_rejection=self.last_rejection,
                    last_rejection_at=self.last_rejection_at, bootstrap_state=self.bootstrap_state)


def explain_reason(reason):
    reason = str(reason)
    labels = {
        'laser height changed': 'Laser height change exceeds the limit',
        'laser plane tilted': 'Laser plane tilt exceeds the limit',
        'odometry reset or implausible motion': 'Odometry reset or implausible motion',
        'odometry time moved backwards during mapping': 'Odometry timestamp moved backwards',
        'nonfinite odometry during mapping': 'Nonfinite odometry',
        'mapping correction exceeds review threshold': 'SLAM pose correction exceeds the protection threshold',
        'nonfinite mapping pose or odometry': 'Nonfinite mapping pose or odometry',
        'baseline graph lost nodes': 'Baseline graph lost nodes',
        'baseline graph deformation requires review': 'Baseline graph deformation requires review',
        'scan buffer exceeded': 'Scan buffer exceeded 200 frames',
        'nonfinite laser transform': 'Nonfinite laser transform',
        'invalid laser orientation': 'Invalid laser orientation',
    }
    for prefix, label in labels.items():
        if reason.startswith(prefix):
            suffix = reason[len(prefix):].strip()
            return label + (': ' + suffix if suffix else '')
    return reason


def mapping_health(session, gate, received_at=0., *, now=None):
    """Classify cached observations; never query services from an HTTP request."""
    now = time.time() if now is None else now
    state = session.get('state', '')
    def result(level, code, title, detail='', action='', cause=''):
        return dict(level=level, code=code, title=title, detail=detail, action=action, cause=cause)
    review = state == 'suspect' and session.get('review_pending')
    if review and session.get('paused'):
        blocker = session.get('review_blocker')
        return result('warning', 'review_blocked' if blocker else 'pose_review',
                      'Mapping paused for review', explain_reason(session['error']),
                      blocker or 'Save the map or open Checkpoints to confirm and resume mapping.',
                      session['error'])
    if state == 'suspect' and not review:
        return result('error', 'protection_triggered', 'Mapping protection triggered; SLAM stopped',
                      explain_reason(session.get('error') or 'Abnormal odometry or pose correction detected.'),
                      'This protection does not control the chassis. Review the cause before starting a new session or restoring a checkpoint. Mapping will not resume automatically.',
                      cause=session.get('error', ''))
    if not review and state not in ('mapping', 'saving'):
        return result('ok', 'inactive', '')
    age = now - session.get('started_at', now)
    if not gate or now - received_at > 5.:
        if age < 5.:
            return result('info', 'waiting_status', 'Waiting for mapping scan status')
        return result('warning', 'status_unavailable', 'Cannot verify scan input to mapping',
                      'Scan gate status is missing or more than 5 seconds old. Mapping health cannot be verified.',
                      'Check the mapping service and scan gate process. Older versions require a restart to report status.')
    bootstrap = gate.get('bootstrap_state', '')
    if bootstrap.startswith('failed:'):
        return result('error', 'scan_gate_failed', 'Mapping scan input stopped', explain_reason(bootstrap[7:].strip()),
                      'Initialization or scan buffering failed. Review the cause and restart the session. Input will not resume automatically.')
    if bootstrap != 'ready':
        return result('info', 'initializing', 'Initializing mapping', f'Scan handover stage: {bootstrap or "waiting"}.')
    warmup = now - max(gate.get('started_at', now), session.get('started_at', 0.)) < 5.
    input_at, forwarded_at = gate.get('last_input_at'), gate.get('last_forwarded_at')
    if not warmup and (input_at is None or now - input_at > 3.):
        return result('warning', 'scan_missing', 'No new scans received for mapping',
                      'No scans have reached the gate for over 3 seconds. The map may have stopped updating.', 'Check the lidar and point-cloud-to-scan service.')
    if not warmup and (forwarded_at is None or now - forwarded_at > 3.):
        reason = gate.get('last_rejection') or 'No usable mapping scans yet; waiting for TF at the scan timestamp may be required.'
        counts = f"Total filtered scans: geometry {gate.get('dropped_nonplanar_scans', 0)}, missing TF {gate.get('dropped_missing_tf_scans', 0)}."
        return result('warning', 'scans_blocked', 'Scans blocked; SLAM is waiting for valid observations',
                      f'{explain_reason(reason)} {counts}',
                      'This warning clears when valid scans resume. Saving checkpoints alone does not mean the map is still updating.',
                      cause='height' if 'height' in reason else 'tilt' if 'tilt' in reason else 'tf' if 'TF' in reason else 'other')
    if review:
        if session.get('review_blocker'):
            return result('warning', 'review_blocked', 'Cannot resume checkpoints',
                          session['review_blocker'], 'Keep the map under review until live data recovers.',
                          cause=session['review_blocker'])
        return result('warning', 'pose_review', 'Mapping continues with checkpoints paused',
                      explain_reason(session['error']),
                      'Check pose, scan alignment and map geometry. Confirm in Mapping checkpoints only if all are correct.',
                      cause=session['error'])
    if session.get('error'):
        return result('warning', 'checkpoint_error', 'Checkpoint save failed', session['error'],
                      'Mapping may still be continuing. Wait for a successful checkpoint before considering progress saved.', cause=session['error'])
    return result('ok', 'healthy', '')
