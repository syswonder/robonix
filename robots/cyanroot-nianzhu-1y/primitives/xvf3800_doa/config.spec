# Driver CMD_INIT configuration; values below are package defaults, not
# calibrated Nianzhu-1Y settings. Set overrides in robonix_manifest*.yaml.
# Invalid documented values fail initialization. See README.md and the
# configuration module for backend prerequisites and cross-field checks.
# Unknown keys are ignored. null zero_offset_deg means uncalibrated.
# Example override: {source: fake_fixed, fake_azimuth_deg: 30.0}.
config:
  # str; non-empty.
  # path or `PATH` name of the XMOS host tool.
  xvf_host_path: xvf_host
  # float, seconds; 0.05 – 2.0 s.
  # time between beats.
  beat_s: 0.15
  # null or number, degrees; finite.
  # chip azimuth that should read as straight ahead; sets `calibrated`.
  zero_offset_deg: null
  # int; 1 or −1.
  # use −1 if the board's azimuth grows clockwise seen from above.
  azimuth_sign: 1
  # float, seconds; 0.05 – 5.0 s.
  # window for `spread_deg`.
  spread_window_s: 0.5
  # float, seconds; 0.05 – 5.0 s.
  # window for `median_deg`.
  median_window_s: 2.0
  # str; `xvf_host`, `fake_fixed`, `fake_sweep`, `fake_silent`.
  # where readings come from.
  source: xvf_host
  # float, degrees; finite.
  # fake talker angle (`fake_fixed`) or start angle (`fake_sweep`, 45 °/s).
  fake_azimuth_deg: 90.0
