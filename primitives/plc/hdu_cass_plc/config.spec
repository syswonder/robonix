# config.spec —— deployment parameter documentation for the hdu_cass_plc semantic layer.
#
# This file is human-readable documentation, not a runtime validation rule; actual
# validation is in hdu_cass_plc/main.py and hdu_cass_plc/link.py (invalid values make INIT fail).
#
# Configuration is split into two places, each with its own responsibility
# --------------------
# **Robot deployment repo root config/workcell.yaml** (only the pointer lives here; the
# `config:` at the top of this file describes only what can be written under the
# manifest config:, not tcp / workspace):
#   Copy config/workcell.example.yaml (a template is shipped in both this package and
#   the deployment repo) to config/workcell.yaml on site.
#   tcp          default target + whitelist
#   workspace    workspace (Cartesian limit box, checked only for MCS targets)
# These describe "what this machine looks like at this workstation"; changing the
# workstation only changes that file.
# Kinematics parameters (DH / tool length / axis direction) are **not in the config**:
# forward and inverse kinematics are done by the PLC, and this package does no
# coordinate conversion.
#
# **Manifest config:** (described by this file):
#   Semantic switches (dof / supports_mcs / reject_zero_target)
#   Transport tuning (timeouts, queue depth, speed estimates)
# This is "how this instance runs", not "what the machine is".
#
# If a request gives target_host / target_port, the request wins; only when left empty
# is the target from workcell.yaml used. The whitelist is also only in workcell.yaml —
# it is the only value that must be changed per machine, and keeping it next to the
# target address avoids "changed one place and forgot the other".

config:
  # ── Semantic layer ───────────────────────────────────────────────────────
  # int, required, 1..6
  # Number of joints of the robot; determines the length of ACS requests and the
  # count returned by get_state(ACS).
  # **No default value**: misconfiguring it will not raise an error, it will silently
  # truncate/zero-pad, so missing or out-of-range directly makes INIT fail. The upper
  # limit 6 = protocol on-wire dimension (firmware parses the payload as 6 int32).
  # Joint names are auto-generated as J1..J<dof> and used only for logs.
  # Change this line when changing the robot; the MCS dimension is fixed at 6 and is
  # unaffected by it.
  dof: 3

  # bool, default true
  # Whether this instance claims to support MCS (Cartesian) externally. When false,
  # requests with coord_system=1 are rejected before any frame is sent
  # (transport_error=7). Turn it off when it is confirmed on site that the PLC has no
  # forward kinematics (FK).
  supports_mcs: true

  # bool, default true
  # Reject targets where all joint angles are 0. Reason: empty requests constructed by
  # an agent are naturally all-zero, and allowing them would mean "one sentence sends
  # the axis group rushing back to zero". The HOME target is decided by the PLC and is
  # not guaranteed to be all-zero.
  # Applies only to move; home sends the native HOME with no payload.
  reject_zero_target: true

  # bool, default true
  # On shutdown (Ctrl-C / rbnx shutdown), first send one POWER_OFF to each target this
  # process has connected to, then close the session with 0x0A. Enabled by default:
  # otherwise after "stop Robonix" the servos remain enabled, leaving one less
  # safeguard when touching the axis group on site.
  # Preconditions and costs:
  #   1. Not an emergency stop, and does not abort in-flight motion; there is no STOP
  #      in the protocol. Vertical axes may sag at the moment of disabling — this is
  #      inherent to POWER_OFF itself.
  #   2. Frames are sent only to targets **this process has actually connected to**;
  #      no new connection is opened for power-off (if the PLC is already powered off,
  #      a new connection would just hang on the handshake timeout and stall shutdown).
  #   3. Each target waits at most power_timeout_s; failures only log and the shutdown
  #      still completes normally.
  # Setting false = shutdown only closes the session without touching the servos (for
  # example, on-site requirements that "stopping the stack must not change enable state").
  shutdown_power_off: true

  # str, default "config/workcell.yaml"
  # Workcell config file. Relative path resolution order:
  #   1. Absolute path
  #   2. <deployment repo root>/<workcell_file>   ← normal deployments take this route
  #      Deployment root = the first directory walking up from the package root that
  #      contains robonix_manifest*.yaml
  #   3. $RBNX_INVOCATION_CWD/<workcell_file>  (current rbnx sets it to the deployment manifest dir)
  #   4. ./<workcell_file> (current working directory)
  #   5. <package root>/<workcell_file>                 ← standalone repo development / unit tests
  # Sections in the file: tcp / workspace; HOME pose is defined by the PLC.
  # Not found / unparseable both make INIT fail; it will not degrade into "no limits,
  # empty address".
  # Restart the stack after changing it (loaded once at INIT, not read per command).
  workcell_file: "config/workcell.yaml"

  # ── Transport (validated by hdu_cass_plc/link.py) ────────────────────────
  # Target address, port, and whitelist are **not here**: they are in the tcp section
  # of workcell.yaml, defined in one place. Writing allowed_hosts / default_port here
  # will produce a warning and be ignored (workcell.yaml wins), and will not make INIT
  # fail.
  # Because "writing half in each place" is exactly what we want to avoid.

  # float, unit seconds
  connect_timeout_s: 3.0

  # float, unit seconds
  # Single round-trip timeout for PING / READ_POS (real machine rtt ≈ 10 ms).
  io_timeout_s: 3.0

  # float, unit seconds
  # Wait upper bound for POWER_ON/OFF. The firmware waits for ARM1_powerDone before
  # replying ACK; internal upper bound is 20 s, so default 25 s. Using io_timeout(3 s)
  # will inevitably misjudge as timeout.
  # Must be >= io_timeout_s, otherwise INIT fails.
  power_timeout_s: 25.0

  # float, unit seconds
  # Maximum time a single request waits for the same target's serial lock (seconds);
  # timeout returns transport_error=5.
  # Queue depth upper bound is governed by max_queue_depth.
  # The PLC is single-session, only one command can be in flight at a time.
  queue_timeout_s: 5.0

  # int, ≥ 1
  max_queue_depth: 8

  # float, seconds, default: 0 (no reclamation)
  # How long idle before releasing the connection. 0 = persistent. **Recommended to keep 0**:
  # the PLC is single-connection; each disconnect costs one chance to be usable, and it
  # only listens again after completing the 0x0A handshake.
  idle_timeout_s: 0.0

  # float; the following speeds are **only used to estimate ACK timeouts** and do not
  # change the machine's actual speed.
  # The protocol has no speed field (the new command set removed SET_PARAM); speed is
  # determined by PLC-side constants.
  # Real speed control could only be done via software interpolation, which is a
  # design change, not a config item.
  # move_speed_mm_s is used only for timeout estimation of **MCS** targets; ACS targets
  # directly use unknown_move_timeout_s (joint angles have no comparable "distance").
  move_speed_mm_s: 200.0
  # No longer participates in any estimation (ACS no longer estimates timeouts by angle).
  # Kept only for compatibility with old manifests; writing another value will not
  # raise an error or change behavior.
  move_speed_deg_s: 90.0
  # ACK wait upper bound for native HOME; must be > 0 and >= io_timeout_s.
  home_timeout_s: 120.0

  # float, unit seconds
  # MOVE wait upper bound when there is no position reference (first connection, just
  # reconnected). Consistent with firmware ARM1_tsWaitMov = 120000 cycles. Better to
  # wait longer than to misjudge as timeout.
  unknown_move_timeout_s: 120.0

  # float, seconds; cooldown after a connection failure; no SYN is sent during it.
  connect_backoff_s: 5.0

  # float, seconds; after connecting, if PING gets no reply, how long to wait before
  # retrying (there is about an 8 s gap between the PLC disconnecting and Accepting
  # again). 0 = no retry.
  reconnect_grace_s: 8.0
