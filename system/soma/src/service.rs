// SPDX-License-Identifier: MulanPSL-2.0

use crate::pb::contracts::{
    robonix_system_soma_footprint_server::RobonixSystemSomaFootprint,
    robonix_system_soma_get_health_server::RobonixSystemSomaGetHealth,
    robonix_system_soma_get_urdf_server::RobonixSystemSomaGetUrdf,
    robonix_system_soma_get_yaml_server::RobonixSystemSomaGetYaml,
    robonix_system_soma_health_server::RobonixSystemSomaHealth,
};
use crate::pb::geometry_msgs::Point;
use crate::pb::soma::{
    ActuatorState, ComponentStatus, GetFootprintRequest, GetFootprintResponse, GetHealthRequest,
    GetHealthResponse, GetUrdfRequest, GetUrdfResponse, GetYamlRequest, GetYamlResponse, Metric,
    Scalar, SomaHealthSnapshot, StreamHealthRequest, UrdfAsset,
};
use crate::runtime_state::{
    FieldReading, GRASP_HOLDING, GRASP_NOT_HOLDING, GRASP_SLIPPING, MOTION_MOVING, MOTION_STOPPED,
    RuntimeStateStore,
};
use crate::store::{SomaBody, StoreError};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use tokio::sync::{RwLock, broadcast};
use tokio_stream::wrappers::ReceiverStream;
use tonic::{Request, Response, Status};

#[derive(Debug)]
pub struct SomaService {
    body: Arc<SomaBody>,
    runtime: RuntimeStateStore,
    snapshot_state: Arc<RwLock<SnapshotState>>,
    snapshot_tx: broadcast::Sender<SomaHealthSnapshot>,
    next_seq: AtomicU64,
}

/// Latest published snapshot plus the lease that keeps a health primitive's
/// reading authoritative. While `primitive_valid_until` is in the future the
/// ROS-derived fallback stays silent, so the two publishers cannot interleave.
#[derive(Debug, Default)]
struct SnapshotState {
    latest: Option<SomaHealthSnapshot>,
    primitive_valid_until: Option<u64>,
}

impl SomaService {
    /// Initialize runtime fallback state and the broadcast channel for health clients.
    pub fn new(body: Arc<SomaBody>) -> Self {
        Self::with_runtime(body, RuntimeStateStore::new())
    }

    pub fn with_runtime(body: Arc<SomaBody>, runtime: RuntimeStateStore) -> Self {
        let (snapshot_tx, _) = broadcast::channel(16);
        Self {
            body,
            runtime,
            snapshot_state: Arc::default(),
            snapshot_tx,
            next_seq: AtomicU64::new(1),
        }
    }

    pub fn runtime(&self) -> RuntimeStateStore {
        self.runtime.clone()
    }

    /// Publish the ROS-derived fallback unless a health primitive lease is active.
    pub async fn publish_runtime_snapshot(&self) -> anyhow::Result<()> {
        let mut snapshot = self.to_health_snapshot(0).await?;
        let mut state = self.snapshot_state.write().await;
        if let Some(deadline) = state.primitive_valid_until
            && deadline > robonix_chronos_clock::steady_time()?.timestamp_ns
        {
            return Ok(());
        }
        snapshot.seq = self.next_sequence();
        state.latest = Some(snapshot.clone());
        state.primitive_valid_until = None;
        drop(state);
        let _ = self.snapshot_tx.send(snapshot);
        Ok(())
    }

    /// Publish a health-primitive snapshot and suppress fallback until its TTL expires.
    pub async fn publish_primitive_snapshot(
        &self,
        mut snapshot: SomaHealthSnapshot,
    ) -> anyhow::Result<()> {
        let ttl_ns = u64::from(snapshot.ttl_ms.max(1)) * 1_000_000;
        snapshot.soma_ts_ns = unix_time_ns()?;
        snapshot.seq = self.next_sequence();
        let mut state = self.snapshot_state.write().await;
        // Clone before starting the TTL; commit only after the clock read succeeds.
        let latest = snapshot.clone();
        let deadline = robonix_chronos_clock::steady_time()?
            .timestamp_ns
            .checked_add(ttl_ns)
            .ok_or_else(|| anyhow::anyhow!("Chronos steady deadline overflow"))?;
        state.latest = Some(latest);
        state.primitive_valid_until = Some(deadline);
        drop(state);
        let _ = self.snapshot_tx.send(snapshot);
        Ok(())
    }

    fn next_sequence(&self) -> u64 {
        self.next_seq.fetch_add(1, Ordering::Relaxed)
    }

    fn map_lookup_error(error: StoreError) -> Status {
        match error {
            StoreError::NotFound(_) => Status::not_found(error.to_string()),
            StoreError::MissingFootprint(_) => Status::failed_precondition(error.to_string()),
        }
    }

    /// Project the latest ROS runtime samples into the Soma health wire model.
    async fn to_health_snapshot(&self, seq: u64) -> anyhow::Result<SomaHealthSnapshot> {
        const HEALTH_OK: u32 = 0;
        const HEALTH_STALE: u32 = 3;
        const KIND_BODY: u32 = 1;
        const KIND_ARM: u32 = 2;
        const KIND_JOINT: u32 = 4;
        const KIND_GRIPPER: u32 = 6;
        const KIND_WHEEL: u32 = 5;
        const OP_UNKNOWN: u32 = 0;
        const OP_IDLE: u32 = 3;
        const OP_ACTIVE: u32 = 4;
        const QUALITY_VALID: u32 = 0;
        const QUALITY_STALE: u32 = 1;
        const QUALITY_UNAVAILABLE: u32 = 2;
        const QUALITY_INVALID: u32 = 3;
        let reading_scalar = |fresh: bool, reading: FieldReading<f64>, unit: &str| match reading {
            FieldReading::Valid(v) if fresh => scalar(v, unit, QUALITY_VALID),
            FieldReading::Valid(v) => scalar(v, unit, QUALITY_STALE),
            FieldReading::Unavailable => scalar(0.0, unit, QUALITY_UNAVAILABLE),
            FieldReading::Invalid if fresh => scalar(0.0, unit, QUALITY_INVALID),
            FieldReading::Invalid => scalar(0.0, unit, QUALITY_STALE),
        };
        let enum_reading = |r: FieldReading<u8>| match r {
            FieldReading::Valid(v) => FieldReading::Valid(f64::from(v)),
            FieldReading::Unavailable => FieldReading::Unavailable,
            FieldReading::Invalid => FieldReading::Invalid,
        };
        let runtime = self.runtime.snapshot().await?;
        let runtime_detail = runtime.warnings.join("; ");
        let mut components = vec![component(
            "body",
            "",
            KIND_BODY,
            &self.body.robot_id,
            HEALTH_OK,
            OP_ACTIVE,
            &runtime_detail,
        )];
        let mut actuators = Vec::new();
        let mut metrics = Vec::new();
        for arm in runtime.arms {
            let arm_id = format!("body/arm/{}", arm.provider_id);
            let quality = if arm.fresh {
                QUALITY_VALID
            } else {
                QUALITY_STALE
            };
            components.push(component(
                &arm_id,
                "body",
                KIND_ARM,
                &arm.provider_id,
                if arm.fresh { HEALTH_OK } else { HEALTH_STALE },
                OP_ACTIVE,
                &format!("age_sec={:.3}", arm.age_sec),
            ));
            for (index, name) in arm.names.iter().enumerate() {
                let joint_id = format!("{arm_id}/{name}");
                components.push(component(
                    &joint_id,
                    &arm_id,
                    KIND_JOINT,
                    name,
                    if arm.fresh { HEALTH_OK } else { HEALTH_STALE },
                    OP_IDLE,
                    "",
                ));
                actuators.push(actuator(
                    joint_id,
                    name.clone(),
                    scalar(
                        arm.positions.get(index).copied().unwrap_or_default(),
                        "rad",
                        quality,
                    ),
                    arm.fresh,
                ));
            }
        }
        for gripper in runtime.grippers {
            let id = format!("body/gripper/{}", gripper.provider_id);
            let op_state = if !gripper.fresh
                || matches!(gripper.grasp_state, FieldReading::Invalid)
                || matches!(gripper.motion_state, FieldReading::Invalid)
            {
                OP_UNKNOWN
            } else if gripper.motion_state == FieldReading::Valid(MOTION_MOVING)
                || matches!(
                    gripper.grasp_state,
                    FieldReading::Valid(GRASP_HOLDING | GRASP_SLIPPING)
                )
            {
                OP_ACTIVE
            } else if gripper.motion_state == FieldReading::Valid(MOTION_STOPPED)
                || gripper.grasp_state == FieldReading::Valid(GRASP_NOT_HOLDING)
            {
                OP_IDLE
            } else {
                OP_UNKNOWN
            };
            components.push(component(
                &id,
                "body",
                KIND_GRIPPER,
                &gripper.provider_id,
                if gripper.fresh {
                    HEALTH_OK
                } else {
                    HEALTH_STALE
                },
                op_state,
                &format!("age_sec={:.3}", gripper.age_sec),
            ));
            actuators.push(actuator(
                id.clone(),
                gripper.provider_id,
                reading_scalar(gripper.fresh, gripper.opening_width_m, "m"),
                gripper.fresh,
            ));
            metrics.extend([
                metric_from_scalar(
                    &id,
                    "grasp_state",
                    reading_scalar(gripper.fresh, enum_reading(gripper.grasp_state), "enum"),
                ),
                metric_from_scalar(
                    &id,
                    "motion_state",
                    reading_scalar(gripper.fresh, enum_reading(gripper.motion_state), "enum"),
                ),
            ]);
        }
        for chassis in runtime.chassis {
            let id = format!("body/chassis/{}", chassis.sample.provider_id);
            let quality = if chassis.fresh {
                QUALITY_VALID
            } else {
                QUALITY_STALE
            };
            components.push(component(
                &id,
                "body",
                KIND_WHEEL,
                &chassis.sample.provider_id,
                if chassis.fresh {
                    HEALTH_OK
                } else {
                    HEALTH_STALE
                },
                if chassis.moving { OP_ACTIVE } else { OP_IDLE },
                &format!("age_sec={:.3}", chassis.age_sec),
            ));
            let linear_speed = chassis
                .sample
                .linear
                .iter()
                .map(|v| v * v)
                .sum::<f64>()
                .sqrt();
            let angular_speed = chassis
                .sample
                .angular
                .iter()
                .map(|v| v * v)
                .sum::<f64>()
                .sqrt();
            metrics.extend([
                metric(&id, "linear_speed", linear_speed, "m/s", quality),
                metric(&id, "angular_speed", angular_speed, "rad/s", quality),
                metric(
                    &id,
                    "moving",
                    if chassis.moving { 1.0 } else { 0.0 },
                    "bool",
                    quality,
                ),
            ]);
        }
        let timestamp_ns = (runtime.observed_at_unix * 1_000_000_000.0) as i64;
        Ok(SomaHealthSnapshot {
            schema_version: 1,
            body_id: self.body.robot_id.clone(),
            seq,
            source_ts_ns: timestamp_ns,
            soma_ts_ns: timestamp_ns,
            ttl_ms: 2_000,
            components,
            actuators,
            power_sources: Vec::new(),
            // joint_states and odometry do not prove that motion is safe.
            // A health primitive may populate this once it has real e-stop and
            // protective-stop inputs; until then the safety state is unknown.
            safety: None,
            safety_endpoints: Vec::new(),
            faults: Vec::new(),
            metrics,
        })
    }
}

/// Build a position-only runtime actuator record for an arm joint or gripper.
fn actuator(
    component_id: String,
    joint_name: String,
    position: Scalar,
    communication_ok: bool,
) -> ActuatorState {
    ActuatorState {
        component_id,
        joint_name,
        position: Some(position),
        velocity: None,
        effort: None,
        current: None,
        voltage: None,
        motor_temp: None,
        driver_temp: None,
        torque_enabled: true,
        brake_engaged: false,
        communication_ok,
        vendor_mode: 0,
        vendor_error_code: 0,
        status_flags: 0,
    }
}

/// Wrap a raw reading as a wire Scalar carrying its unit and quality flag.
fn scalar(value: f64, unit: &str, quality: u32) -> Scalar {
    Scalar {
        value,
        unit: unit.into(),
        quality,
    }
}

/// Build one named metric for a component from a single scalar reading.
fn metric(component_id: &str, name: &str, value: f64, unit: &str, quality: u32) -> Metric {
    metric_from_scalar(component_id, name, scalar(value, unit, quality))
}

fn metric_from_scalar(component_id: &str, name: &str, value: Scalar) -> Metric {
    Metric {
        component_id: component_id.into(),
        name: name.into(),
        value: Some(value),
        source_key: "soma_runtime_state".into(),
    }
}

fn component(
    id: &str,
    parent_id: &str,
    kind: u32,
    name: &str,
    health: u32,
    operational_state: u32,
    detail: &str,
) -> ComponentStatus {
    ComponentStatus {
        id: id.into(),
        parent_id: parent_id.into(),
        kind,
        name: name.into(),
        frame_id: String::new(),
        model: String::new(),
        serial: String::new(),
        health,
        operational_state,
        present: true,
        online: health != 3,
        detail: detail.into(),
    }
}

#[tonic::async_trait]
impl RobonixSystemSomaGetHealth for SomaService {
    async fn get_health(
        &self,
        _request: Request<GetHealthRequest>,
    ) -> Result<Response<GetHealthResponse>, Status> {
        Ok(Response::new(GetHealthResponse {
            snapshot: self.snapshot_state.read().await.latest.clone(),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemSomaHealth for SomaService {
    type StreamHealthStream = ReceiverStream<Result<SomaHealthSnapshot, Status>>;

    async fn stream_health(
        &self,
        _request: Request<StreamHealthRequest>,
    ) -> Result<Response<Self::StreamHealthStream>, Status> {
        let mut input = self.snapshot_tx.subscribe();
        let latest = Arc::clone(&self.snapshot_state);
        let (output, receiver) = tokio::sync::mpsc::channel(16);
        tokio::spawn(async move {
            if let Some(snapshot) = latest.read().await.latest.clone()
                && output.send(Ok(snapshot)).await.is_err()
            {
                return;
            }
            loop {
                match input.recv().await {
                    Ok(snapshot) => {
                        if output.send(Ok(snapshot)).await.is_err() {
                            break;
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        });
        Ok(Response::new(ReceiverStream::new(receiver)))
    }
}

#[tonic::async_trait]
impl RobonixSystemSomaGetYaml for SomaService {
    async fn get_yaml(
        &self,
        request: Request<GetYamlRequest>,
    ) -> Result<Response<GetYamlResponse>, Status> {
        let req = request.into_inner();
        let body = self
            .body
            .resolve(&req.robot_id)
            .map_err(Self::map_lookup_error)?;
        Ok(Response::new(GetYamlResponse {
            robot_id: body.robot_id.clone(),
            yaml_text: body.yaml_text.clone(),
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemSomaGetUrdf for SomaService {
    async fn get_urdf(
        &self,
        request: Request<GetUrdfRequest>,
    ) -> Result<Response<GetUrdfResponse>, Status> {
        let req = request.into_inner();
        let body = self
            .body
            .resolve(&req.robot_id)
            .map_err(Self::map_lookup_error)?;
        let assets = if req.include_assets {
            let body = Arc::clone(&self.body);
            tokio::task::spawn_blocking(move || body.read_urdf_assets())
                .await
                .map_err(|error| Status::internal(format!("join URDF asset reader: {error}")))?
                .map_err(|error| Status::failed_precondition(error.to_string()))?
                .into_iter()
                .map(|asset| UrdfAsset {
                    path: asset.path,
                    data: asset.data,
                })
                .collect()
        } else {
            Vec::new()
        };
        Ok(Response::new(GetUrdfResponse {
            robot_id: body.robot_id.clone(),
            urdf_xml: body.urdf_xml.clone(),
            assets,
        }))
    }
}

#[tonic::async_trait]
impl RobonixSystemSomaFootprint for SomaService {
    async fn get_footprint(
        &self,
        _request: Request<GetFootprintRequest>,
    ) -> Result<Response<GetFootprintResponse>, Status> {
        let footprint = self.body.footprint().map_err(Self::map_lookup_error)?;
        Ok(Response::new(GetFootprintResponse {
            points: footprint
                .points
                .iter()
                .map(|point| Point {
                    x: point.x,
                    y: point.y,
                    z: 0.0,
                })
                .collect(),
            base_frame: footprint.base_frame.clone(),
            inscribed_radius_m: footprint.inscribed_radius_m,
            circumscribed_radius_m: footprint.circumscribed_radius_m,
        }))
    }
}

/// Reject unavailable reference time and timestamps outside the signed wire range.
fn unix_time_ns() -> std::io::Result<i64> {
    i64::try_from(robonix_chronos_clock::wall_timestamp_ns()?).map_err(std::io::Error::other)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pb::contracts::{
        robonix_system_soma_footprint_client::RobonixSystemSomaFootprintClient,
        robonix_system_soma_footprint_server::RobonixSystemSomaFootprintServer,
        robonix_system_soma_get_urdf_client::RobonixSystemSomaGetUrdfClient,
        robonix_system_soma_get_urdf_server::RobonixSystemSomaGetUrdfServer,
        robonix_system_soma_get_yaml_client::RobonixSystemSomaGetYamlClient,
        robonix_system_soma_get_yaml_server::RobonixSystemSomaGetYamlServer,
    };
    use std::time::Duration;
    use tokio::net::TcpListener;
    use tokio_stream::wrappers::TcpListenerStream;

    fn fixture_body() -> Arc<SomaBody> {
        let yaml_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join("testing/fixtures/test_ci/soma.yaml");
        Arc::new(SomaBody::load(&yaml_path).expect("load fixture body"))
    }

    #[tokio::test]
    async fn get_yaml_returns_raw_text() {
        let service = SomaService::new(fixture_body());
        let response = service
            .get_yaml(Request::new(GetYamlRequest {
                robot_id: "test_ci_robot".into(),
            }))
            .await
            .expect("get yaml")
            .into_inner();
        assert_eq!(response.robot_id, "test_ci_robot");
        assert!(response.yaml_text.contains("robot:"));
    }

    #[tokio::test]
    async fn get_urdf_returns_xml_text() {
        let service = SomaService::new(fixture_body());
        let response = service
            .get_urdf(Request::new(GetUrdfRequest {
                robot_id: "".into(),
                include_assets: false,
            }))
            .await
            .expect("get urdf")
            .into_inner();
        assert_eq!(response.robot_id, "test_ci_robot");
        assert!(response.urdf_xml.contains("<robot name=\"test_ci_robot\">"));
    }

    #[tokio::test]
    async fn get_footprint_returns_the_declared_polygon() {
        let service = SomaService::new(fixture_body());
        let response = service
            .get_footprint(Request::new(GetFootprintRequest {}))
            .await
            .expect("get footprint")
            .into_inner();
        assert_eq!(response.base_frame, "base_link");
        assert_eq!(response.points.len(), 4);
        assert_eq!(response.points[0].x, 0.2);
        assert_eq!(response.points[0].y, 0.1);
        assert!((response.inscribed_radius_m - 0.1).abs() < 1e-9);
    }

    #[tokio::test]
    async fn health_snapshot_is_explicit_when_no_samples_exist() {
        let service = SomaService::new(fixture_body());
        service.publish_runtime_snapshot().await.unwrap();
        let response = service
            .get_health(Request::new(GetHealthRequest {}))
            .await
            .expect("get health")
            .into_inner();
        let snapshot = response.snapshot.expect("snapshot");
        assert_eq!(snapshot.body_id, "test_ci_robot");
        assert_eq!(snapshot.seq, 1);
        let body = snapshot
            .components
            .iter()
            .find(|component| component.id == "body")
            .expect("body component");
        assert!(body.parent_id.is_empty());
        assert!(body.detail.contains("no chassis odometry sample"));
    }

    /// Primitive data suppresses fallback only for the advertised lease.
    #[tokio::test]
    async fn primitive_snapshot_wins_until_its_ttl_expires() {
        let service = SomaService::new(fixture_body());
        let mut primitive = service.to_health_snapshot(0).await.unwrap();
        primitive.ttl_ms = 20;
        primitive.components[0].detail = "primitive".into();
        service.publish_primitive_snapshot(primitive).await.unwrap();
        service.publish_runtime_snapshot().await.unwrap();

        let active = service
            .get_health(Request::new(GetHealthRequest {}))
            .await
            .expect("get primitive health")
            .into_inner()
            .snapshot
            .expect("primitive snapshot");
        assert_eq!(active.seq, 1);
        assert_eq!(active.components[0].detail, "primitive");

        tokio::time::sleep(Duration::from_millis(25)).await;
        service.publish_runtime_snapshot().await.unwrap();
        let fallback = service
            .get_health(Request::new(GetHealthRequest {}))
            .await
            .expect("get fallback health")
            .into_inner()
            .snapshot
            .expect("fallback snapshot");
        assert_eq!(fallback.seq, 2);
        assert_ne!(fallback.components[0].detail, "primitive");
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn primitive_deadline_keeps_boundaries_and_failed_reads_atomic() {
        crate::clock_faults::run_case_with_fixture(
            "service::tests::primitive_deadline_keeps_boundaries_and_failed_reads_atomic",
            &[],
            include_str!("../tests/clock_failure.c"),
            || {
                tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .unwrap()
                    .block_on(exercise_primitive_deadline());
            },
        );
    }

    #[cfg(target_os = "linux")]
    async fn exercise_primitive_deadline() {
        // SAFETY: the child preloads the fixture defining this exact C signature.
        let set_clock: unsafe extern "C" fn(i32, u64, nix::libc::c_long) = unsafe {
            let symbol = nix::libc::dlsym(nix::libc::RTLD_DEFAULT, c"soma_test_clock".as_ptr());
            assert!(!symbol.is_null());
            std::mem::transmute(symbol)
        };
        let clock = |after, steady, offset| {
            // SAFETY: the function changes only this test thread's fixture policy.
            unsafe { set_clock(after, steady, offset) }
        };
        const START: u64 = 100_000_000_000;
        let service = SomaService::new(fixture_body());
        clock(0, START, 0);
        let mut primitive = service.to_health_snapshot(0).await.unwrap();
        primitive.ttl_ms = 0;
        primitive.components[0].detail = "primitive".into();
        service
            .publish_primitive_snapshot(primitive.clone())
            .await
            .unwrap();
        let first = service.snapshot_state.read().await.latest.clone().unwrap();
        assert_eq!(first.ttl_ms, 0);
        clock(0, START + 999_999, 0);
        service.publish_runtime_snapshot().await.unwrap();
        assert_eq!(
            service.snapshot_state.read().await.latest,
            Some(first.clone())
        );
        clock(0, START + 1_000_000, 0);
        service.publish_runtime_snapshot().await.unwrap();
        assert_ne!(service.snapshot_state.read().await.latest, Some(first));

        primitive.ttl_ms = 20;
        clock(0, START + 2_000_000, 0);
        service
            .publish_primitive_snapshot(primitive.clone())
            .await
            .unwrap();
        clock(0, START + 21_000_000, 0);
        service
            .publish_primitive_snapshot(primitive.clone())
            .await
            .unwrap();
        clock(0, START + 22_000_000, 86_400);
        service.publish_runtime_snapshot().await.unwrap();
        clock(0, START + 22_500_000, -86_400);
        service.publish_runtime_snapshot().await.unwrap();
        let state = service.snapshot_state.read().await;
        let latest = state.latest.clone();
        let deadline = state.primitive_valid_until;
        assert_eq!(deadline, Some(START + 41_000_000));
        assert_eq!(latest.as_ref().unwrap().components[0].detail, "primitive");
        drop(state);

        let mut updates = service.snapshot_tx.subscribe();
        // Reference sampling reads monotonic twice; the lease read is the third.
        clock(3, START + 23_000_000, 0);
        assert!(
            service
                .publish_primitive_snapshot(primitive.clone())
                .await
                .is_err()
        );
        // Runtime snapshot reads reference plus sample age before checking the lease.
        clock(4, START + 41_000_000, 0);
        assert!(service.publish_runtime_snapshot().await.is_err());
        let state = service.snapshot_state.read().await;
        assert_eq!(state.latest, latest);
        assert_eq!(state.primitive_valid_until, deadline);
        assert!(matches!(
            updates.try_recv(),
            Err(broadcast::error::TryRecvError::Empty)
        ));
        drop(state);
        clock(0, START + 41_000_000, 0);
        service.publish_runtime_snapshot().await.unwrap();
        assert_ne!(service.snapshot_state.read().await.latest, latest);

        let state = service.snapshot_state.write().await;
        let publication = service.publish_primitive_snapshot(primitive);
        tokio::pin!(publication);
        // Poll through reference sampling into the contended state lock.
        assert!(matches!(
            std::future::poll_fn(|cx| std::task::Poll::Ready(publication.as_mut().poll(cx))).await,
            std::task::Poll::Pending
        ));
        clock(0, START + 100_000_000, 0);
        drop(state);
        publication.await.unwrap();
        assert_eq!(
            service.snapshot_state.read().await.primitive_valid_until,
            Some(START + 120_000_000)
        );
        let state = service.snapshot_state.read().await;
        let latest = state.latest.clone();
        let deadline = state.primitive_valid_until;
        drop(state);
        clock(0, u64::MAX, 0);
        assert!(
            service
                .publish_primitive_snapshot(latest.clone().unwrap())
                .await
                .unwrap_err()
                .to_string()
                .contains("deadline overflow")
        );
        let state = service.snapshot_state.read().await;
        assert_eq!(state.latest, latest);
        assert_eq!(state.primitive_valid_until, deadline);
        drop(state);
        clock(0, 0, 0);
    }

    #[tokio::test]
    async fn unknown_robot_maps_to_not_found() {
        let service = SomaService::new(fixture_body());
        let status = service
            .get_yaml(Request::new(GetYamlRequest {
                robot_id: "missing".into(),
            }))
            .await
            .expect_err("missing robot should fail");
        assert_eq!(status.code(), tonic::Code::NotFound);
    }

    #[tokio::test]
    async fn grpc_clients_call_yaml_and_urdf_services() {
        let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind");
        let addr = listener.local_addr().expect("local addr");
        let service = Arc::new(SomaService::new(fixture_body()));
        tokio::spawn(async move {
            tonic::transport::Server::builder()
                .add_service(RobonixSystemSomaGetYamlServer::from_arc(Arc::clone(
                    &service,
                )))
                .add_service(RobonixSystemSomaGetUrdfServer::from_arc(Arc::clone(
                    &service,
                )))
                .add_service(RobonixSystemSomaFootprintServer::from_arc(service))
                .serve_with_incoming(TcpListenerStream::new(listener))
                .await
                .expect("serve");
        });

        let endpoint = format!("http://{addr}");
        let mut yaml_client = RobonixSystemSomaGetYamlClient::connect(endpoint.clone())
            .await
            .expect("connect yaml");
        let mut urdf_client = RobonixSystemSomaGetUrdfClient::connect(endpoint)
            .await
            .expect("connect urdf");
        let mut footprint_client =
            RobonixSystemSomaFootprintClient::connect(format!("http://{addr}"))
                .await
                .expect("connect footprint");

        let yaml = yaml_client
            .get_yaml(GetYamlRequest {
                robot_id: "test_ci_robot".into(),
            })
            .await
            .expect("get yaml")
            .into_inner();
        let urdf = urdf_client
            .get_urdf(GetUrdfRequest {
                robot_id: "test_ci_robot".into(),
                include_assets: false,
            })
            .await
            .expect("get urdf")
            .into_inner();
        let footprint = footprint_client
            .get_footprint(GetFootprintRequest {})
            .await
            .expect("get footprint")
            .into_inner();

        assert!(yaml.yaml_text.contains("Soma v2 test fixture robot"));
        assert!(urdf.urdf_xml.contains("<link name=\"base_link\"/>"));
        assert_eq!(footprint.points.len(), 4);
    }

    #[tokio::test]
    async fn projects_gripper_state_into_health_snapshot() {
        let service = SomaService::new(fixture_body());
        let now = unix_time_ns().unwrap() as f64 / 1_000_000_000.0;
        service
            .runtime()
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"jodell_gripper","received_at_unix":{now},"opening_width_valid":true,"opening_width_m":0.018,"grasp_state":2,"motion_state":0}}"#
            ))
            .await
            .unwrap();
        service.publish_runtime_snapshot().await.unwrap();
        let snapshot = service
            .get_health(Request::new(GetHealthRequest {}))
            .await
            .expect("get health")
            .into_inner()
            .snapshot
            .expect("snapshot");

        let comp = snapshot
            .components
            .iter()
            .find(|c| c.id == "body/gripper/jodell_gripper")
            .expect("gripper component");
        assert_eq!(comp.kind, 6);
        assert_eq!(comp.operational_state, 4);

        let actuator = snapshot
            .actuators
            .iter()
            .find(|a| a.component_id == "body/gripper/jodell_gripper")
            .expect("gripper actuator");
        let pos = actuator.position.as_ref().expect("position scalar");
        assert!((pos.value - 0.018).abs() < 1e-9);
        assert_eq!(pos.unit, "m");
        assert_eq!(pos.quality, 0);

        let grasp = snapshot
            .metrics
            .iter()
            .find(|m| m.component_id == "body/gripper/jodell_gripper" && m.name == "grasp_state")
            .expect("grasp_state metric")
            .value
            .as_ref()
            .expect("grasp scalar");
        assert_eq!(grasp.value, 2.0);
        assert_eq!(grasp.quality, 0);

        let motion = snapshot
            .metrics
            .iter()
            .find(|m| m.component_id == "body/gripper/jodell_gripper" && m.name == "motion_state")
            .expect("motion_state metric")
            .value
            .as_ref()
            .expect("motion scalar");
        assert_eq!(motion.quality, 2);

        service
            .runtime()
            .apply_line(&format!(
                r#"{{"kind":"gripper_state","provider_id":"bad_gripper","received_at_unix":{now},"opening_width_valid":true,"opening_width_m":null,"grasp_state":9,"motion_state":0}}"#
            ))
            .await
            .unwrap();
        service.publish_runtime_snapshot().await.unwrap();
        let bad = service
            .get_health(Request::new(GetHealthRequest {}))
            .await
            .expect("get health")
            .into_inner()
            .snapshot
            .expect("snapshot");
        let bad_comp = bad
            .components
            .iter()
            .find(|c| c.id == "body/gripper/bad_gripper")
            .expect("bad gripper component");
        assert_eq!(bad_comp.operational_state, 0);
        let bad_pos = bad
            .actuators
            .iter()
            .find(|a| a.component_id == "body/gripper/bad_gripper")
            .and_then(|a| a.position.as_ref())
            .expect("bad position");
        assert_eq!(bad_pos.quality, 3);
    }
}
