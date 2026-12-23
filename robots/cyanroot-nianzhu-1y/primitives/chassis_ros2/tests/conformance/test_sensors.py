"""Section 7: odometry, laser, IMU, health."""

import math

from support import close


def test_o1_odom_frames_yaw_range_and_body_velocity(chassis):
    cfg = chassis.config()
    seen = []
    chassis.schedule(0.5, lambda: seen.append(chassis.odom()))
    chassis.move(linear_x=0.1, angular_z=0.2, duration_sec=1.0)
    assert close(seen[0]["vx"], 0.1) and close(seen[0]["wz"], 0.2)
    assert seen[0]["vy"] == 0.0
    odom = chassis.odom()
    assert odom["frame_id"] == cfg["odom_frame"]
    assert odom["child_frame_id"] == cfg["base_frame"]
    chassis.move(rotate_deg=270.0)
    yaw = chassis.odom()["yaw"]
    assert -math.pi < yaw <= math.pi
    assert close(yaw, math.radians(270.0 + 0.2 * 180.0 / math.pi) - 2 * math.pi, 0.03)


def test_s1_scan_geometry(chassis):
    cfg = chassis.config()
    scan = chassis.scan()
    inc = math.radians(cfg["scan_angle_increment_deg"])
    n = round(2 * math.pi / inc)
    assert scan["frame_id"] == cfg["laser_frame"]
    assert close(scan["angle_increment"], inc)
    assert close(scan["angle_min"], -math.pi)
    assert close(scan["angle_max"], -math.pi + (n - 1) * inc)
    assert len(scan["ranges"]) == n
    assert scan["range_min"] == cfg["scan_range_min_m"]
    assert scan["range_max"] == cfg["scan_range_max_m"]


def test_s2_scan_binning(chassis):
    inc = math.radians(chassis.config()["scan_angle_increment_deg"])
    n = round(2 * math.pi / inc)
    chassis.fake_set(scan_points=[
        (0.002, 2.0, True),
        (0.004, 1.5, True),             # same bin, shorter range wins
        (math.pi, 1.0, True),           # wraps to -pi: bin 0
        (math.pi / 2 + 0.002, 3.0, False),   # marked invalid
        (-math.pi / 2 + 0.002, 0.01, True),  # below range_min
        (0.5 + 0.002, 30.0, True),           # above range_max
        (-math.pi + 0.002 + 2 * math.pi * 3, 4.0, True),  # wraps several turns
    ])
    ranges = chassis.scan()["ranges"]

    def bin_of(angle):
        return int(math.floor((angle + math.pi) / inc))

    assert ranges[bin_of(0.002)] == 1.5
    assert ranges[0] == 1.0
    assert ranges[bin_of(math.pi / 2 + 0.002)] == math.inf
    assert ranges[bin_of(-math.pi / 2 + 0.002)] == math.inf
    assert ranges[bin_of(0.502)] == math.inf
    filled = [i for i, r in enumerate(ranges) if r != math.inf]
    assert filled == [0, bin_of(0.002)]
    assert len(ranges) == n


def test_i1_imu_without_orientation(chassis):
    seen = []
    chassis.schedule(0.5, lambda: seen.append(chassis.imu()))
    chassis.move(rotate_deg=90.0)
    imu = seen[0]
    assert imu["frame_id"] == chassis.config()["imu_frame"]
    assert tuple(imu["orientation"]) == (0.0, 0.0, 0.0, 1.0)
    assert imu["orientation_covariance"][0] == -1.0
    assert len(imu["orientation_covariance"]) == 9
    assert close(imu["angular_velocity"][2], chassis.config()["max_angular_rps"])
    assert len(imu["linear_acceleration"]) == 3


def test_h1_battery_reading_defaults(chassis):
    state = chassis.health_state()
    battery = state["readings"][0]
    assert battery["name"] == "battery"
    assert battery["battery_percent"] == 80.0
    assert battery["voltage"] == -1.0 and state["voltage"] == -1.0
    assert battery["temp_c"] == -1.0 and battery["current_a"] == -1.0
    assert state["remaining_s"] == -1
    assert [r["name"] for r in state["readings"]] == ["battery"]


def test_h1_values_estop_and_faults(chassis):
    chassis.fake_set(battery_percent=55.0, voltage=24.5, charging=True,
                     estop=True, faults=["motor_overcurrent", "lidar_dirty"])
    state = chassis.health_state()
    assert state["voltage"] == 24.5 and state["charging"] is True
    names = [r["name"] for r in state["readings"]]
    assert names == ["battery", "estop", "fault:motor_overcurrent", "fault:lidar_dirty"]
    assert state["readings"][0]["battery_percent"] == 55.0
    for reading in state["readings"][1:]:
        assert reading["battery_percent"] == -1.0 and reading["voltage"] == -1.0
    chassis.fake_set(estop=False, faults=[])
    assert [r["name"] for r in chassis.health_state()["readings"]] == ["battery"]


def test_h3_estop_fails_navigation_at_next_periodic_task(chassis):
    run = chassis.navigate(2.0, 0.0, 0.0)["run_id"]
    chassis.fake_set(estop=True)
    chassis.advance(chassis.config()["control_period_sec"])
    status = chassis.nav_status(run)
    assert status["state"] == "failed"
    assert status["detail"]
