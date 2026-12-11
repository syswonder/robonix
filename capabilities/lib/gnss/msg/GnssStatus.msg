# Status of one GNSS receiver for the latest navigation solution it reported.
#
# Providers publish this at least once per second, including while no position
# solution exists, so consumers can tell a receiver that is alive but unfixed
# from one that is disconnected or silent. The fix and velocity topic contracts
# carry the measurements themselves; this message carries solution quality,
# input ages, and the state of the receiver link and correction stream.
#
# Missing values are explicit: floating-point fields use NaN, integer and enum
# fields use their *_UNKNOWN constant, and text fields are empty. A freshly
# zero-initialized message is not a meaningful status; providers fill every
# field on each publish.

# Publish time on the provider clock; frame_id is the antenna frame used by
# the fix stream.
std_msgs/Header header

# Solution state of the latest sample. This is the authoritative solution
# quality field; consumers must use it and not re-derive quality elsewhere.
uint8 STATE_NO_DATA = 0
uint8 STATE_STALE = 1
uint8 STATE_NO_FIX = 2
uint8 STATE_SINGLE = 3
uint8 STATE_DGPS = 4
uint8 STATE_PPS = 5
uint8 STATE_RTK_FIXED = 6
uint8 STATE_RTK_FLOAT = 7
uint8 STATE_DEAD_RECKONING = 8
uint8 STATE_MANUAL = 9
uint8 STATE_SIMULATION = 10
uint8 STATE_UNKNOWN_QUALITY = 11
uint8 state

# GGA field 6 quality of the latest solution: 0 no fix, 1 single, 2 DGPS,
# 3 PPS, 4 RTK fixed, 5 RTK float, 6 dead reckoning; other values are
# receiver-specific. QUALITY_UNKNOWN when the receiver has not reported one.
# Debugging aid only; consumers must use `state`.
int8 QUALITY_UNKNOWN = -1
int8 receiver_quality

# Age in seconds on the provider clock: fix_age_s is the age of the latest
# position sample (valid or not), measurement_age_s the age of the latest
# receiver measurement. NaN before the first such sample.
float64 fix_age_s
float64 measurement_age_s

# Satellites used and HDOP from the latest GGA. SATELLITES_UNKNOWN and NaN
# when the receiver does not report them. HDOP must not be used to derive
# position covariance.
uint16 SATELLITES_UNKNOWN = 65535
uint16 satellites
float32 hdop

# Age of the receiver's differential corrections (GGA field 13) in seconds;
# NaN when not reported or when the receiver is not differential.
float32 differential_age_s

# Receiver UTC of the latest GGA exactly as reported (hhmmss.ss); empty when
# absent.
string utc_time

# Stamp of the NavSatFix sample this status corresponds to; fix_stamp_valid is
# false until the provider has published one.
builtin_interfaces/Time fix_stamp
bool fix_stamp_valid

# Source of the position covariance in the corresponding NavSatFix sample:
# whether the receiver reported it or the provider derived it. Consumers that
# require receiver-reported accuracy check for COVARIANCE_SOURCE_RECEIVER.
uint8 COVARIANCE_SOURCE_UNKNOWN = 0
uint8 COVARIANCE_SOURCE_RECEIVER = 1
uint8 COVARIANCE_SOURCE_DERIVED = 2
uint8 position_covariance_source

# Link to the receiver, transport-neutral. LINK_UP means the provider can
# exchange data with the receiver; link_error carries the provider diagnostic
# text when it is not up. Protocol-specific details and counters (serial
# errors, malformed NMEA sentences) are provider diagnostics, not part of
# this contract.
uint8 LINK_UNKNOWN = 0
uint8 LINK_UP = 1
uint8 LINK_DOWN = 2
uint8 link_state
string link_error

# Differential correction stream feeding the receiver, however it is
# delivered (NTRIP, radio, vendor service). correction_age_s is the age of the
# latest correction data received by the provider (NaN when none has
# arrived); corrections_fresh is the provider's judgement that corrections
# are current. Provider-specific phases and failures (connecting,
# authentication, retry) map to CORRECTION_DOWN.
uint8 CORRECTION_UNKNOWN = 0
uint8 CORRECTION_DISABLED = 1
uint8 CORRECTION_DOWN = 2
uint8 CORRECTION_UP = 3
uint8 correction_state
float32 correction_age_s
bool corrections_fresh

# Age of the latest velocity sample on the provider clock; NaN when no sample
# has been published. The velocity contract carries the sample with its
# stamp and frame.
float64 velocity_age_s

# Stamp of the published TwistStamped sample. The stamp is usable while that
# velocity is current and valid. A valid stamp can refer to a different
# receiver epoch than fix_stamp, for example during asynchronous updates.
builtin_interfaces/Time velocity_stamp
bool velocity_stamp_valid
bool velocity_matches_fix

# Receiver-reported horizontal speed accuracy in m/s for velocity_stamp.
# NaN if unavailable or if velocity_stamp_valid is false.
float64 speed_accuracy_mps

# Receiver measurement time in milliseconds for fix_stamp. Providers may use
# an arbitrary origin and unwrap receiver clock rollovers. Repeated receiver
# measurements keep the same value. Do not substitute ROS receipt time.
uint64 solution_epoch_ms
bool solution_epoch_valid
