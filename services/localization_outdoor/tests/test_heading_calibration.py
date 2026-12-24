import math
import pytest

from localization_outdoor.heading_calibration import HeadingCalibration
from test_inputs import config


def test_manual_calibration_applies_and_survives_restart(tmp_path):
    from localization_outdoor.heading_calibration import apply_manual_heading
    from localization_outdoor.estimator import RtkImuFeedback
    settings = config()
    settings.update(estimator_mode='rtk', run_dir=str(tmp_path))
    settings['fusion']['auto_heading_calibration'] = True
    engine = RtkImuFeedback(settings['origin'], settings)
    result = apply_manual_heading(settings, engine, {'old_offset_rad':0., 'offset_rad':-.8})
    assert result['ok'] and engine.heading_offset == pytest.approx(-.8)
    restarted = RtkImuFeedback(settings['origin'], settings)
    assert restarted.heading_offset == pytest.approx(-.8)
    before = (tmp_path/'heading_calibration.json').read_bytes()
    for payload in ({'old_offset_rad':0., 'offset_rad':1.},
                    {'old_offset_rad':-.8, 'offset_rad':float('nan')}):
        with pytest.raises(ValueError):
            apply_manual_heading(settings, restarted, payload)
        assert (tmp_path/'heading_calibration.json').read_bytes() == before
        assert restarted.heading_offset == pytest.approx(-.8)


def test_save_failure_keeps_previous_live_offset(tmp_path, monkeypatch):
    from localization_outdoor.heading_calibration import apply_manual_heading
    from localization_outdoor.estimator import RtkImuFeedback
    settings = config()
    settings.update(estimator_mode='rtk', run_dir=str(tmp_path))
    settings['fusion']['auto_heading_calibration'] = True
    engine = RtkImuFeedback(settings['origin'], settings)
    def fail(self):
        self.storage_error = 'disk error'
    monkeypatch.setattr(HeadingCalibration, 'save', fail)
    with pytest.raises(ValueError, match='disk error'):
        apply_manual_heading(settings, engine, {'old_offset_rad':0., 'offset_rad':1.})
    assert engine.heading_offset == 0. and not (tmp_path/'heading_calibration.json').exists()


def test_stationary_noise_reversing_and_inaccurate_fixes_do_not_calibrate(tmp_path):
    settings = config()
    settings["run_dir"] = str(tmp_path)
    calibration = HeadingCalibration(settings)
    for index in range(60):
        calibration.observe([0.15 * math.sin(index), 0.12 * math.cos(index)], 0.05, 0.0, index, 3.0)
    assert calibration.pending_offset is None
    calibration.reset_segment()
    for index in range(60):
        calibration.observe([-0.2 * index, 0.0], 0.05, 0.0, 60 + index, 3.0)
    assert calibration.pending_offset is None
    calibration.reset_segment()
    for index in range(20):
        calibration.observe([0.15 * index, 0.0], 0.5, -0.4, 120 + index, 3.0)
    assert calibration.pending_offset is None
    assert not (tmp_path / "heading_calibration.json").exists()
