# Runtime config accepted by the Jetson health primitive.
#
# Documents the mapping passed as this package's `config:` value in
# robonix_manifest.yaml. Defaults and validation live in
# jetson_health/config.py; unknown keys are logged and ignored.

config:
  # string, default: "/".
  # Filesystem root that contains sys/. Only change it for tests or when
  # sysfs is bind-mounted elsewhere (e.g. inside a container).
  sysfs_root: /

  # list of strings (or comma-separated string), default: [cpu, gpu, soc, tj].
  # A thermal zone is reported when its lower-cased `type` starts with one of
  # these prefixes. `tj` is the junction temperature (maximum over on-die
  # sensors). Must not be empty.
  thermal_prefixes: [cpu, gpu, soc, tj]

  # float, degrees Celsius, defaults: -40.0 / 150.0.
  # Plausibility window. A reading outside it, or an unreadable one, is
  # reported as temp_c = -1 (sensor not available), not as a fault.
  # temp_min_c must be lower than temp_max_c.
  temp_min_c: -40.0
  temp_max_c: 150.0

  # float, seconds, default: 1.0, minimum 0.05.
  # Interval between frames on robonix/primitive/health/stream.
  stream_period_s: 1.0

  # string, default: VDD_IN.
  # INA3221 rail label whose bus voltage becomes HealthState.voltage.
  # When no rail has this label the top-level voltage is -1.
  input_rail: VDD_IN
