# Robonix Outdoor Localization Service

**English** | [Chinese](README-zh.md)

This service estimates the robot's outdoor pose and velocity from GNSS and IMU messages. The sensor primitives own the serial links and RTK correction connection. Localization publishes ROS 2 odometry, map pose, TF and readiness for Mapping, Navigation and Scene.

## Inputs and outputs

| Input | Contract and meaning                                                                                                                                                                                                                                                                                  |
| ----- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| GNSS  | `robonix/primitive/gnss/{fix,rtk_status,velocity}` from the same provider. The fix is the antenna's WGS84 position, velocity is receiver-reported horizontal ENU ground velocity, and central `gnss/msg/GnssStatus` supplies solution quality, sample association, correction age and speed accuracy. |
| IMU   | `robonix/primitive/imu/{imu,angular_velocity,status}` from the same provider. The independent gyro stream supplies fresh angular velocity when attitude messages are interrupted. ESKF also requires `robonix/primitive/imu/inertial`.                                                                |

Use `provider_ids.gnss` and `provider_ids.imu` for Atlas discovery, or `topic_remap` for explicit topic bindings. Receiver-reported speed accuracy takes precedence. Use `velocity_accuracy_mps` only for a measured deployment bound and confirm it with `velocity_accuracy_confirmed`. Match the GNSS driver and Robonix central schema when upgrading.

| Output                                | Meaning                                                                                                                                                                        |
| ------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `robonix/service/localization/odom`   | `nav_msgs/msg/Odometry` in `odom` with child `base_link`. Velocity may be estimated by the ESKF.                                                                               |
| `robonix/service/localization/pose`   | `geometry_msgs/msg/PoseWithCovarianceStamped` for the robot in `map`.                                                                                                          |
| `robonix/service/localization/status` | JSON in `std_msgs/msg/String`. Includes navigation and capture readiness, RTK grade, heading, velocity and diagnostics. See [paired map/odom poses](docs/navigation-cycle.md). |
| TF                                    | This instance owns dynamic `map → odom` and `odom → base_link`. Set `publish_imu_tf: true` only if this instance also owns the static IMU mounting transform.                  |

## Estimators and heading

- **Legacy (default).** Integrates receiver horizontal ground velocity and uses the corrected IMU heading. The local and map outputs share the configured body and north references.
- **Legacy with `imu.course_heading: true`.** Uses the compass for initial alignment, then integrates gyro heading. After about one second of continuous valid RTK Fix, eligible forward motion can correct heading from GNSS ground course after antenna lever-arm compensation. The correction is limited to 3°/s and applied at most once per GNSS epoch. Float, low speed, poor speed accuracy, sharp turns and large heading disagreement inhibit correction. Use this option for longitudinal driving. A gyro gap over 0.5 s blocks output until the localization process is reinitialized. The option is off by default.
- **ESKF.** Uses a 15-state filter with inertial propagation, horizontal GNSS position/velocity updates and magnetic heading observations. Use the IMU primitive's inertial device profile. Default initialization requires 5 seconds of stationary IMU data and 2 seconds of usable RTK. During RTK loss, it can continue publishing an inertial estimate with growing uncertainty. Readiness is reported separately, and recovery is exposed through `fusion.recovery_id`. Navigation uses that signal to replan and requires RTK to confirm arrival. GNSS altitude and floor localization are outside the estimator's scope.
- **RTK baseline.** `estimator_mode: rtk` reports the direct antenna position without lever-arm compensation or extrapolation between fixes. Consult [the configuration schema](config.spec) before selecting an estimator for a deployment.

## Deployment configuration

Add outdoor localization to your robot deployment manifest (`robonix_manifest.yaml`):

```yaml
service:
  - name: localization_outdoor
    path: ${ROBONIX_SOURCE_PATH}/services/localization_outdoor
    config:
      origin:
        lat: 30.2616
        lon: 120.1214
        alt: 20.0
      require_map_reference: false
      provider_ids:
        gnss: gnss
        imu: imu
```

All accepted fields, types, defaults, and constraints are defined in [`config.spec`](config.spec).

## Deploy and bind a map

Measure `antenna_xy_m` from `base_link` to the antenna, calibrate `imu.base_from_imu_rotation` and the north correction, and configure a fixed WGS84 `origin` for the site. The [deployment example](config/deployment.example.yaml) contains sample values. Set the calibration and feedback confirmations from the actual installation.

```bash
source /opt/ros/humble/setup.bash
bash scripts/build.sh
```

The build requires Robonix API/codegen, ROS 2 Humble, colcon and NumPy, and generates the ROS 2 `gnss` bindings from the central catalog. Set `LOCALIZATION_PYTHON` to select a compatible interpreter. Run `rbnx build` and `rbnx boot` from the full robot deployment. Driver INIT resolves input providers and starts the worker. Activation and fresh, valid inputs are required before reporting ready.

For a new `base_link` map, start with `require_map_reference: false` and use the same configured WGS84 origin in Mapping. Wait for `capture_ready` before recording. For execution on a saved map, Scene supplies the loaded map ID, version and origin through Driver INIT and ACTIVATE. With `require_map_reference: true`, localization withholds odometry and TF until a map reference is bound. Route coordinates represent `base_link` in this workflow, and Mapping uses the compensated pose directly.

## Tests and diagnostics

Run `PYTHONPATH=. python3 -m pytest -q` in the package environment. The [validation notes](docs/VALIDATION.md) describe the virtual GNSS/IMU and Nav2 checks and their hardware coverage. Inspect `imu_stream` for input interruptions and `fusion` for estimate validity, uncertainty, outage duration and RTK recovery.
