// SPDX-License-Identifier: MulanPSL-2.0

use robonix_scribe::warn;
use serde::Deserialize;
use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};
use tokio::sync::RwLock;

pub const FRESHNESS_SECS: f64 = 2.0;

pub const GRASP_NOT_HOLDING: u8 = 1;
pub const GRASP_HOLDING: u8 = 2;
pub const GRASP_SLIPPING: u8 = 3;

pub const MOTION_MOVING: u8 = 1;
pub const MOTION_STOPPED: u8 = 2;

/// Tri-state validity of one gripper observation field before freshness aging.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FieldReading<T> {
    /// Device reported an in-contract observation.
    Valid(T),
    /// Observation is absent (`opening_width_valid == false` or `UNKNOWN == 0`).
    Unavailable,
    /// Device reported an out-of-contract value (negative/non-finite width or unknown enum code).
    Invalid,
}

/// Thread-safe store holding the latest ROS 2 runtime samples received by Soma.
#[derive(Clone, Debug, Default)]
pub struct RuntimeStateStore {
    /// Latest per-provider samples and reader warnings protected by a read-write lock.
    inner: Arc<RwLock<RuntimeState>>,
}

/// Mutable runtime sample tables indexed by capability `provider_id`.
#[derive(Clone, Debug, Default)]
struct RuntimeState {
    /// Latest `robonix/primitive/arm/joint_states` sample per arm provider.
    arms: BTreeMap<String, JointSample>,
    /// Latest `robonix/primitive/gripper/state` sample per gripper provider.
    grippers: BTreeMap<String, GripperSample>,
    /// Latest `robonix/primitive/chassis/odom` sample per chassis provider.
    chassis: BTreeMap<String, OdomSample>,
    /// Bounded diagnostic warnings emitted by `soma_runtime_ros.py`.
    warnings: Vec<String>,
}

/// One `robonix/primitive/arm/joint_states` observation decoded by the ROS 2 reader.
#[derive(Clone, Debug, Deserialize)]
pub struct JointSample {
    /// Capability provider instance that published the message.
    pub provider_id: String,
    /// Local Unix timestamp (seconds) when Soma received the message.
    pub received_at_unix: f64,
    /// Ordered joint names matching `positions` by index.
    #[serde(default)]
    pub names: Vec<String>,
    /// Measured joint positions matching `names` by index.
    #[serde(default)]
    pub positions: Vec<f64>,
}

/// One `robonix/primitive/gripper/state` observation decoded by the ROS 2 reader.
#[derive(Clone, Debug, Deserialize)]
pub struct GripperSample {
    /// Capability provider instance that published the message.
    pub provider_id: String,
    /// Local Unix timestamp (seconds) when Soma received the message.
    pub received_at_unix: f64,
    /// Acquisition time (Unix seconds) from `GripperState.stamp`; `None` when the provider left it at `(0, 0)`.
    #[serde(default)]
    pub stamp_unix: Option<f64>,
    /// Whether `opening_width_m` was marked valid by the provider.
    #[serde(default)]
    pub opening_width_valid: bool,
    /// Finite clear opening width in metres when `opening_width_valid` holds; `None` if omitted or non-finite.
    #[serde(default)]
    pub opening_width_m: Option<f64>,
    /// Device-reported `GraspState` constant (`0` = unknown).
    #[serde(default)]
    pub grasp_state: u8,
    /// Device-reported `MotionState` constant (`0` = unknown).
    #[serde(default)]
    pub motion_state: u8,
}

/// One `robonix/primitive/chassis/odom` observation decoded by the ROS 2 reader.
#[derive(Clone, Debug, Deserialize)]
pub struct OdomSample {
    /// Capability provider instance that published the message.
    pub provider_id: String,
    /// Local Unix timestamp (seconds) when Soma received the message.
    pub received_at_unix: f64,
    /// Linear twist `[vx, vy, vz]` in metres per second.
    #[serde(default)]
    pub linear: [f64; 3],
    /// Angular twist `[wx, wy, wz]` in radians per second.
    #[serde(default)]
    pub angular: [f64; 3],
}

#[derive(Clone, Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum MonitorEvent {
    Ready { subscriptions: usize },
    JointState(JointSample),
    GripperState(GripperSample),
    Odom(OdomSample),
    Warning { message: String },
}

/// Point-in-time view of all runtime samples evaluated against `FRESHNESS_SECS`.
#[derive(Clone, Debug)]
pub struct RuntimeSnapshot {
    /// Unix timestamp (seconds) when this snapshot was evaluated.
    pub observed_at_unix: f64,
    /// Freshness-evaluated arm joint samples.
    pub arms: Vec<ArmSnapshot>,
    /// Freshness-evaluated gripper state samples.
    pub grippers: Vec<GripperSnapshot>,
    /// Freshness-evaluated chassis odometry samples.
    pub chassis: Vec<ChassisSnapshot>,
    /// Reader warnings plus missing-source notices.
    pub warnings: Vec<String>,
}

/// Freshness-evaluated joint feedback for one arm provider.
#[derive(Clone, Debug)]
pub struct ArmSnapshot {
    /// Capability provider instance that published the joint state.
    pub provider_id: String,
    /// Ordered joint names reported by the provider.
    pub names: Vec<String>,
    /// Measured joint positions aligned with `names`.
    pub positions: Vec<f64>,
    /// Whether the sample arrived within `FRESHNESS_SECS`.
    pub fresh: bool,
    /// Elapsed seconds since Soma received the sample.
    pub age_sec: f64,
}

/// Freshness-evaluated state feedback for one gripper provider.
#[derive(Clone, Debug)]
pub struct GripperSnapshot {
    /// Capability provider instance that published the gripper state.
    pub provider_id: String,
    /// Validated clear opening width in metres, or absent/invalid status.
    pub opening_width_m: FieldReading<f64>,
    /// Validated `GraspState` (`1..=3`), or absent/invalid status.
    pub grasp_state: FieldReading<u8>,
    /// Validated `MotionState` (`1..=2`), or absent/invalid status.
    pub motion_state: FieldReading<u8>,
    /// Whether the sample arrived within `FRESHNESS_SECS`.
    pub fresh: bool,
    /// Elapsed seconds since the provider acquired the sample (`stamp`), or since Soma received it when `stamp` is unset.
    pub age_sec: f64,
}

/// Freshness-evaluated odometry feedback for one chassis provider.
#[derive(Clone, Debug)]
pub struct ChassisSnapshot {
    /// Latest raw odometry sample received from the chassis provider.
    pub sample: OdomSample,
    /// Whether the sample is fresh and exceeds the linear or angular motion threshold.
    pub moving: bool,
    /// Whether the sample arrived within `FRESHNESS_SECS`.
    pub fresh: bool,
    /// Elapsed seconds since Soma received the sample.
    pub age_sec: f64,
}

impl RuntimeStateStore {
    pub fn new() -> Self {
        Self::default()
    }

    pub async fn apply_line(&self, line: &str) -> Result<(), serde_json::Error> {
        let event: MonitorEvent = serde_json::from_str(line)?;
        let mut state = self.inner.write().await;
        match event {
            MonitorEvent::Ready { subscriptions } => {
                let _ = subscriptions;
            }
            MonitorEvent::JointState(sample) => {
                state.arms.insert(sample.provider_id.clone(), sample);
            }
            MonitorEvent::GripperState(sample) => {
                state.grippers.insert(sample.provider_id.clone(), sample);
            }
            MonitorEvent::Odom(sample) => {
                state.chassis.insert(sample.provider_id.clone(), sample);
            }
            MonitorEvent::Warning { message } => {
                if !state.warnings.contains(&message) {
                    warn!("[soma/state] {message}");
                    state.warnings.push(message);
                    state.warnings.truncate(32);
                }
            }
        }
        Ok(())
    }

    pub async fn snapshot(&self) -> RuntimeSnapshot {
        let now = now_unix();
        let state = self.inner.read().await;
        let mut warnings = state.warnings.clone();
        let arms: Vec<ArmSnapshot> = state
            .arms
            .values()
            .map(|sample| {
                let age_sec = (now - sample.received_at_unix).max(0.0);
                ArmSnapshot {
                    provider_id: sample.provider_id.clone(),
                    names: sample.names.clone(),
                    positions: sample.positions.clone(),
                    fresh: age_sec <= FRESHNESS_SECS,
                    age_sec,
                }
            })
            .collect();
        let grippers: Vec<GripperSnapshot> = state
            .grippers
            .values()
            .map(|sample| {
                let age_sec = (now - sample.stamp_unix.unwrap_or(sample.received_at_unix)).max(0.0);
                let opening_width_m = match (sample.opening_width_valid, sample.opening_width_m) {
                    (false, _) => FieldReading::Unavailable,
                    (true, Some(w)) if w >= 0.0 => FieldReading::Valid(w),
                    (true, _) => FieldReading::Invalid,
                };
                let grasp_state = match sample.grasp_state {
                    0 => FieldReading::Unavailable,
                    GRASP_NOT_HOLDING | GRASP_HOLDING | GRASP_SLIPPING => {
                        FieldReading::Valid(sample.grasp_state)
                    }
                    _ => FieldReading::Invalid,
                };
                let motion_state = match sample.motion_state {
                    0 => FieldReading::Unavailable,
                    MOTION_MOVING | MOTION_STOPPED => FieldReading::Valid(sample.motion_state),
                    _ => FieldReading::Invalid,
                };
                GripperSnapshot {
                    provider_id: sample.provider_id.clone(),
                    opening_width_m,
                    grasp_state,
                    motion_state,
                    fresh: age_sec <= FRESHNESS_SECS,
                    age_sec,
                }
            })
            .collect();
        let chassis: Vec<ChassisSnapshot> = state
            .chassis
            .values()
            .cloned()
            .map(|sample| {
                let age_sec = (now - sample.received_at_unix).max(0.0);
                let fresh = age_sec <= FRESHNESS_SECS;
                let linear_speed = sample.linear.iter().map(|v| v * v).sum::<f64>().sqrt();
                let angular_speed = sample.angular.iter().map(|v| v * v).sum::<f64>().sqrt();
                ChassisSnapshot {
                    moving: fresh && (linear_speed > 0.02 || angular_speed > 0.03),
                    sample,
                    fresh,
                    age_sec,
                }
            })
            .collect();
        if arms.is_empty() {
            warnings.push("no arm joint-state sample is available".into());
        }
        if grippers.is_empty() {
            warnings.push("no gripper state sample is available".into());
        }
        if chassis.is_empty() {
            warnings.push("no chassis odometry sample is available".into());
        }
        RuntimeSnapshot {
            observed_at_unix: now,
            arms,
            grippers,
            chassis,
            warnings,
        }
    }
}

fn now_unix() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn decodes_valid_gripper_state_observation() {
        let store = RuntimeStateStore::new();
        let now = now_unix();
        store
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"jodell_gripper","received_at_unix":{now},"opening_width_valid":true,"opening_width_m":0.024,"grasp_state":2,"motion_state":2}}"#
            ))
            .await
            .unwrap();
        let snapshot = store.snapshot().await;
        assert_eq!(snapshot.grippers.len(), 1);
        let gripper = &snapshot.grippers[0];
        assert!(gripper.fresh);
        assert_eq!(gripper.opening_width_m, FieldReading::Valid(0.024));
        assert_eq!(gripper.grasp_state, FieldReading::Valid(GRASP_HOLDING));
        assert_eq!(gripper.motion_state, FieldReading::Valid(MOTION_STOPPED));
    }

    #[tokio::test]
    async fn separates_unavailable_and_out_of_contract_gripper_fields() {
        let store = RuntimeStateStore::new();
        let now = now_unix();
        store
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"a","received_at_unix":{now},"opening_width_valid":false,"opening_width_m":null,"grasp_state":0,"motion_state":0}}"#
            ))
            .await
            .unwrap();
        store
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"b","received_at_unix":{now},"opening_width_valid":true,"opening_width_m":-0.01,"grasp_state":9,"motion_state":7}}"#
            ))
            .await
            .unwrap();
        let snapshot = store.snapshot().await;
        assert_eq!(
            snapshot.grippers[0].opening_width_m,
            FieldReading::Unavailable
        );
        assert_eq!(snapshot.grippers[0].grasp_state, FieldReading::Unavailable);
        assert_eq!(snapshot.grippers[0].motion_state, FieldReading::Unavailable);
        assert_eq!(snapshot.grippers[1].opening_width_m, FieldReading::Invalid);
        assert_eq!(snapshot.grippers[1].grasp_state, FieldReading::Invalid);
        assert_eq!(snapshot.grippers[1].motion_state, FieldReading::Invalid);
    }

    #[tokio::test]
    async fn stale_samples_are_marked_not_fresh() {
        let store = RuntimeStateStore::new();
        let stale = now_unix() - 10.0;
        store
            .apply_line(&format!(
                r#"{{"kind":"odom","provider_id":"base","received_at_unix":{stale},"linear":[0.5,0.0,0.0],"angular":[0.0,0.0,0.0]}}"#
            ))
            .await
            .unwrap();
        store
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"jodell_gripper","received_at_unix":{stale},"opening_width_valid":true,"opening_width_m":0.01,"grasp_state":2,"motion_state":2}}"#
            ))
            .await
            .unwrap();
        let snapshot = store.snapshot().await;
        assert!(!snapshot.chassis[0].fresh);
        assert!(!snapshot.chassis[0].moving);
        assert!(!snapshot.grippers[0].fresh);
    }

    #[tokio::test]
    async fn chassis_velocity_drives_motion_state() {
        let store = RuntimeStateStore::new();
        let now = now_unix();
        store
            .apply_line(&format!(
                r#"{{"kind":"odom","provider_id":"ranger_chassis","received_at_unix":{now},"linear":[0.2,0.0,0.0],"angular":[0.0,0.0,0.0]}}"#
            ))
            .await
            .unwrap();
        assert!(store.snapshot().await.chassis[0].moving);
    }

    #[tokio::test]
    async fn gripper_age_follows_acquisition_stamp() {
        let store = RuntimeStateStore::new();
        let now = now_unix();
        let stamp = now - 30.0;
        store
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"jodell_gripper","received_at_unix":{now},"stamp_unix":{stamp},"opening_width_valid":true,"opening_width_m":0.05,"grasp_state":1,"motion_state":2}}"#
            ))
            .await
            .unwrap();
        let snapshot = store.snapshot().await;
        assert!(!snapshot.grippers[0].fresh);
        assert!(snapshot.grippers[0].age_sec >= 30.0);
    }

    #[tokio::test]
    async fn gripper_without_stamp_falls_back_to_receipt_time() {
        let store = RuntimeStateStore::new();
        let now = now_unix();
        store
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"jodell_gripper","received_at_unix":{now},"stamp_unix":null,"opening_width_valid":true,"opening_width_m":0.05,"grasp_state":1,"motion_state":2}}"#
            ))
            .await
            .unwrap();
        assert!(store.snapshot().await.grippers[0].fresh);
    }
}
