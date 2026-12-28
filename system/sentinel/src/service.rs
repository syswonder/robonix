// SPDX-License-Identifier: MulanPSL-2.0

//! Robot-local Sentinel policy storage, admin management, and dispatch checks.

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use anyhow::{Context, Result};
use chrono::{Datelike, Local, Timelike};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract};
use robonix_atlas::pb::Transport;
use robonix_sentinel::{EvaluationContext, Rule, Sentinel};
use tokio::sync::RwLock;
use tonic::{Request, Response, Status};

use crate::pb::contracts::robonix_system_sentinel_check_call_server::RobonixSystemSentinelCheckCall;
use crate::pb::contracts::robonix_system_sentinel_list_rules_server::RobonixSystemSentinelListRules;
use crate::pb::contracts::robonix_system_sentinel_replace_rules_server::RobonixSystemSentinelReplaceRules;
use crate::pb::keystone::{GetProfileRequest, SystemKeystoneGetProfile};
use crate::pb::pilot::CapabilityCall;
use crate::pb::semantic_map::{GetRobotContextRequest, SystemSceneGetRobotContext};
use crate::pb::sentinel::{
    CheckCallDecision, CheckCallInput, ListRulesRequest, ListRulesResponse, ReplaceRulesRequest,
    ReplaceRulesResponse, check_call_decision::CheckCallDecisionEnum as Effect,
    check_call_input::CheckCallInputEnum as Timing,
};
use crate::pb::soma::{GetHealthRequest, Scalar, SomaHealthSnapshot, SystemSomaGetHealth};
use crate::pb::vitals::{GetVitalsRequest, SystemVitalsGet, VitalsSnapshot};
use robonix_scribe::warn;

const ATLAS_CONTROL_TIMEOUT: Duration = Duration::from_millis(250);
const SNAPSHOT_TIMEOUT: Duration = Duration::from_millis(750);
const ADMIN_RPC_TIMEOUT: Duration = Duration::from_secs(2);

/// A check uses one version of the rules and their required observations.
struct Policy {
    /// Validated rules for evaluating a capability call.
    sentinel: Sentinel,
    /// Context sources referenced by this version of the rules.
    roots: BTreeSet<String>,
}

impl Policy {
    fn new(sentinel: Sentinel) -> Self {
        let roots = sentinel.required_context_roots();
        Self { sentinel, roots }
    }
}

/// JSON rules shared by the check and administrator RPCs.
pub struct SentinelRuntime {
    /// File replaced atomically before a policy becomes active.
    path: PathBuf,
    /// Checks release the lock before fetching observations.
    policy: RwLock<Arc<Policy>>,
}

/// CheckCall and rule administration share the same validated policy.
#[derive(Clone)]
pub struct SentinelServiceImpl {
    /// Resolves Keystone sessions and robot observations.
    pub atlas: AtlasClient,
    /// Identifier used to request capabilities from Atlas.
    pub id: String,
    /// Active robot-wide rules.
    pub runtime: Arc<SentinelRuntime>,
    /// Reject RPCs until activation and after deactivation.
    pub active: tokio::sync::watch::Receiver<bool>,
}

impl SentinelRuntime {
    pub fn load(path: PathBuf, seed: Option<&Path>) -> Result<Arc<Self>> {
        let sentinel = crate::config::load_rules(&path, seed)?;
        Ok(Arc::new(Self {
            path,
            policy: RwLock::new(Arc::new(Policy::new(sentinel))),
        }))
    }

    async fn rules_json(&self) -> Result<String> {
        serde_json::to_string_pretty(self.policy.read().await.sentinel.list_rules())
            .context("serialize Sentinel rules")
    }

    async fn replace_rules(self: &Arc<Self>, raw: &str) -> Result<String, Status> {
        let rules = serde_json::from_str::<Vec<Rule>>(raw)
            .map_err(|error| Status::invalid_argument(format!("parse rules_json: {error}")))?;
        let replacement = Sentinel::new(rules)
            .map_err(|error| Status::invalid_argument(format!("validate rules_json: {error:#}")))?;
        let normalized = serde_json::to_string_pretty(replacement.list_rules())
            .map_err(|error| Status::internal(format!("serialize rules_json: {error}")))?;
        let replacement = Arc::new(Policy::new(replacement));
        let runtime = self.clone();
        // Keep the rename and in-memory update together even if the RPC is cancelled.
        tokio::task::spawn_blocking(move || {
            let mut policy = runtime.policy.blocking_write();
            persist_atomically(&runtime.path, &normalized)
                .map_err(|error| Status::internal(format!("persist Sentinel rules: {error:#}")))?;
            *policy = replacement;
            Ok(normalized)
        })
        .await
        .map_err(|error| Status::internal(format!("replace Sentinel rules: {error}")))?
    }
}

impl SentinelServiceImpl {
    fn ensure_active(&self) -> Result<(), Status> {
        if !*self.active.borrow() {
            return Err(Status::unavailable("Sentinel is inactive"));
        }
        Ok(())
    }

    async fn check(
        &self,
        call: &CapabilityCall,
        mut context: EvaluationContext,
    ) -> robonix_sentinel::Decision {
        let args = match parse_capability_args(&call.args_json) {
            Ok(args) => args,
            Err(decision) => return decision,
        };
        let policy = self.runtime.policy.read().await.clone();
        context.state = collect_trusted_state(&self.atlas, &self.id, &policy.roots).await;
        let now = Local::now();
        context.weekday = now.weekday().number_from_monday() as u8;
        context.minute_of_day = (now.hour() * 60 + now.minute()) as u16;
        policy.sentinel.check(&call.contract_id, &args, &context)
    }
}

fn parse_capability_args(args_json: &str) -> Result<serde_json::Value, robonix_sentinel::Decision> {
    serde_json::from_str(args_json).map_err(|error| robonix_sentinel::Decision {
        allow: false,
        indeterminate: true,
        rule_id: "invalid_args_json".to_owned(),
        reason: format!("capability args_json is not valid JSON: {error}"),
    })
}

fn persist_atomically(path: &Path, contents: &str) -> Result<()> {
    let parent = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    std::fs::create_dir_all(parent)
        .with_context(|| format!("create Sentinel data directory '{}'", parent.display()))?;
    let mut temporary = tempfile::NamedTempFile::new_in(parent)?;
    temporary.write_all(contents.as_bytes())?;
    temporary
        .persist(path)
        .with_context(|| format!("publish Sentinel rules '{}'", path.display()))?;
    Ok(())
}

async fn collect_trusted_state(
    atlas: &AtlasClient,
    consumer_id: &str,
    roots: &BTreeSet<String>,
) -> serde_json::Value {
    let (soma, vitals, scene) = tokio::join!(
        collect_optional_root(roots, "soma", fetch_soma(atlas, consumer_id)),
        collect_optional_root(roots, "vitals", fetch_vitals(atlas, consumer_id)),
        collect_optional_root(roots, "scene", fetch_scene(atlas, consumer_id)),
    );
    let mut state = serde_json::Map::new();
    for (name, value) in [("soma", soma), ("vitals", vitals), ("scene", scene)] {
        if let Some(value) = value {
            state.insert(name.to_owned(), value);
        }
    }
    serde_json::Value::Object(state)
}

async fn collect_optional_root<F>(
    roots: &BTreeSet<String>,
    name: &str,
    fetch: F,
) -> Option<serde_json::Value>
where
    F: std::future::Future<Output = Result<serde_json::Value>>,
{
    if !roots.contains(name) {
        return None;
    }
    Some(match fetch.await {
        Ok(value) => value,
        Err(error) => serde_json::json!({
            "available": false,
            "error": format!("{error:#}"),
        }),
    })
}

async fn read_snapshot<C: ChannelContract>(
    atlas: &AtlasClient,
    consumer_id: &str,
    request: C::Input,
) -> Result<C::Output> {
    let channel = tokio::time::timeout(ATLAS_CONTROL_TIMEOUT, async {
        let providers = atlas
            .clone()
            .flatten_capabilities(C::ID, "", Transport::Grpc)
            .await?;
        let provider = providers
            .first()
            .with_context(|| format!("no Atlas provider for '{}' over gRPC", C::ID))?;
        if providers.len() > 1 {
            warn!(
                "[sentinel] multiple providers for '{}'; using '{}'",
                C::ID,
                provider.provider_id
            );
        }
        atlas
            .connect_channel::<C>(consumer_id, &provider.provider_id, C::ID, Transport::Grpc)
            .await
    })
    .await
    .with_context(|| format!("snapshot '{}' channel setup timed out", C::ID))?
    .with_context(|| format!("connect to '{}'", C::ID))?;
    call_bounded(channel, request, SNAPSHOT_TIMEOUT)
        .await
        .with_context(|| format!("read snapshot '{}'", C::ID))
}

async fn fetch_soma(atlas: &AtlasClient, consumer_id: &str) -> Result<serde_json::Value> {
    let response =
        read_snapshot::<SystemSomaGetHealth>(atlas, consumer_id, GetHealthRequest {}).await?;
    let snapshot = response
        .snapshot
        .context("Soma has not published a health snapshot")?;
    Ok(soma_json(snapshot))
}

fn soma_json(snapshot: SomaHealthSnapshot) -> serde_json::Value {
    let fresh = snapshot_is_fresh(snapshot.soma_ts_ns, snapshot.ttl_ms);
    let mut metadata = serde_json::json!({
        "available": true,
        "fresh": fresh,
        "source_ts_ns": snapshot.source_ts_ns,
        "soma_ts_ns": snapshot.soma_ts_ns,
        "ttl_ms": snapshot.ttl_ms,
    });
    if !fresh {
        return metadata;
    }

    let components = snapshot
        .components
        .into_iter()
        .map(|component| {
            (
                component.id,
                serde_json::json!({
                    "parent_id": component.parent_id,
                    "kind": component.kind,
                    "name": component.name,
                    "frame_id": component.frame_id,
                    "model": component.model,
                    "health": component.health,
                    "operational_state": component.operational_state,
                    "present": component.present,
                    "online": component.online,
                    "detail": component.detail,
                }),
            )
        })
        .collect::<BTreeMap<_, _>>();
    let actuators = snapshot
        .actuators
        .into_iter()
        .map(|actuator| {
            (
                actuator.component_id,
                serde_json::json!({
                    "joint_name": actuator.joint_name,
                    "position": actuator.position.map(scalar_json),
                    "velocity": actuator.velocity.map(scalar_json),
                    "effort": actuator.effort.map(scalar_json),
                    "current": actuator.current.map(scalar_json),
                    "voltage": actuator.voltage.map(scalar_json),
                    "motor_temp": actuator.motor_temp.map(scalar_json),
                    "driver_temp": actuator.driver_temp.map(scalar_json),
                    "torque_enabled": actuator.torque_enabled,
                    "brake_engaged": actuator.brake_engaged,
                    "communication_ok": actuator.communication_ok,
                    "vendor_mode": actuator.vendor_mode,
                    "vendor_error_code": actuator.vendor_error_code,
                    "status_flags": actuator.status_flags,
                }),
            )
        })
        .collect::<BTreeMap<_, _>>();
    let mut metrics = BTreeMap::<String, BTreeMap<String, serde_json::Value>>::new();
    for metric in snapshot.metrics {
        let value = metric.value.map(scalar_json);
        metrics.entry(metric.component_id).or_default().insert(
            metric.name,
            serde_json::json!({"value": value, "source_key": metric.source_key}),
        );
    }
    let safety = snapshot.safety.map(|safety| {
        serde_json::json!({
            "motion_allowed": safety.motion_allowed,
            "motor_power_allowed": safety.motor_power_allowed,
            "aggregate_state": safety.aggregate_state,
            "detail": safety.detail,
        })
    });
    metadata["data"] = serde_json::json!({
        "schema_version": snapshot.schema_version,
        "body_id": snapshot.body_id,
        "seq": snapshot.seq,
        "components": components,
        "actuators": actuators,
        "metrics": metrics,
        "safety": safety,
    });
    metadata
}

fn scalar_json(value: Scalar) -> serde_json::Value {
    serde_json::json!({
        "value": value.value,
        "unit": value.unit,
        "quality": value.quality,
    })
}

fn snapshot_is_fresh(timestamp_ns: i64, ttl_ms: u32) -> bool {
    if timestamp_ns <= 0 || ttl_ms == 0 {
        return false;
    }
    let Ok(now) = SystemTime::now().duration_since(UNIX_EPOCH) else {
        return false;
    };
    let now_ns = i128::try_from(now.as_nanos()).unwrap_or(i128::MAX);
    let timestamp_ns = i128::from(timestamp_ns);
    let age_ns = now_ns.saturating_sub(timestamp_ns);
    age_ns >= 0 && age_ns <= i128::from(ttl_ms) * 1_000_000
}

async fn fetch_vitals(atlas: &AtlasClient, consumer_id: &str) -> Result<serde_json::Value> {
    let response =
        read_snapshot::<SystemVitalsGet>(atlas, consumer_id, GetVitalsRequest {}).await?;
    let snapshot = response.snapshot.context("Vitals returned no snapshot")?;
    Ok(vitals_json(snapshot))
}

fn vitals_json(snapshot: VitalsSnapshot) -> serde_json::Value {
    let power = snapshot.power.map(|power| {
        serde_json::json!({
            "battery_percent": power.battery_percent,
            "voltage": power.voltage,
            "charging": power.charging,
            "remaining_s": power.remaining_s,
        })
    });
    let components = snapshot
        .components
        .into_iter()
        .map(|component| {
            (
                component.name,
                serde_json::json!({
                    "health": component.health,
                    "detail": component.detail,
                    "value": component.value,
                    "threshold": component.threshold,
                }),
            )
        })
        .collect::<BTreeMap<_, _>>();
    let bodies = snapshot
        .bodies
        .into_iter()
        .map(|body| {
            let body_components = body
                .components
                .into_iter()
                .map(|component| {
                    let component_key = if component.id.is_empty() {
                        component.name.clone()
                    } else {
                        component.id
                    };
                    (
                        component_key,
                        serde_json::json!({
                            "name": component.name,
                            "kind": component.kind,
                            "temperature": component.temperature,
                            "error_code": component.error_code,
                            "enabled": component.enabled,
                            "parent_id": component.parent_id,
                            "model": component.model,
                        }),
                    )
                })
                .collect::<BTreeMap<_, _>>();
            (
                body.body_type,
                serde_json::json!({
                    "model": body.model,
                    "state": body.state,
                    "message": body.message,
                    "components": body_components,
                }),
            )
        })
        .collect::<BTreeMap<_, _>>();
    serde_json::json!({
        "available": true,
        "data": {
            "ts_ns": snapshot.ts_ns,
            "power": power,
            "components": components,
            "bodies": bodies,
        }
    })
}

async fn fetch_scene(atlas: &AtlasClient, consumer_id: &str) -> Result<serde_json::Value> {
    let response =
        read_snapshot::<SystemSceneGetRobotContext>(atlas, consumer_id, GetRobotContextRequest {})
            .await?;
    let fresh = response.pose_known && !response.stale;
    let mut output = serde_json::json!({
        "available": true,
        "fresh": fresh,
        "reason": response.reason,
        "observed_at_unix": response.observed_at_unix,
        "snapshot_at_unix": response.snapshot_at_unix,
    });
    if fresh {
        let nearby_objects = response
            .nearby_objects
            .into_iter()
            .map(|object| {
                serde_json::json!({
                    "id": object.id,
                    "label": object.label,
                    "x": object.x,
                    "y": object.y,
                    "z": object.z,
                    "yaw": object.yaw,
                    "size_x": object.size_x,
                    "size_y": object.size_y,
                    "size_z": object.size_z,
                    "frame_id": object.frame_id,
                    "observation_count": object.observation_count,
                    "last_seen_unix": object.last_seen_unix,
                })
            })
            .collect::<Vec<_>>();
        output["data"] = serde_json::json!({
            "map_id": response.map_id,
            "pose": {"x": response.x, "y": response.y, "z": response.z, "yaw": response.yaw},
            "region_id": response.region_id,
            "region_name": response.region_name,
            "containing_area_ids": response.containing_area_ids,
            "containing_area_names": response.containing_area_names,
            "nearby_objects": nearby_objects,
        });
    }
    Ok(output)
}

async fn call_bounded<C: ChannelContract>(
    channel: Channel<C>,
    request: C::Input,
    timeout: Duration,
) -> Result<C::Output> {
    // A dropped policy request must still release its Channel.
    tokio::spawn(async move {
        let response = tokio::time::timeout(timeout, channel.call(request)).await;
        let id = &channel.channel_id;
        match tokio::time::timeout(ATLAS_CONTROL_TIMEOUT, channel.close()).await {
            Ok(Ok(())) => {}
            Ok(Err(error)) => warn!("[sentinel] close Atlas channel '{id}' failed: {error:#}"),
            Err(_) => warn!("[sentinel] close Atlas channel '{id}' is still pending"),
        }
        response?
    })
    .await?
}

async fn require_admin(atlas: &AtlasClient, consumer_id: &str, token: &str) -> Result<(), Status> {
    if token.is_empty() {
        return Err(Status::unauthenticated("login session is required"));
    }
    let provider_id =
        std::env::var("ROBONIX_KEYSTONE_PROVIDER_ID").unwrap_or_else(|_| "keystone".into());
    let channel = tokio::time::timeout(
        ATLAS_CONTROL_TIMEOUT,
        atlas.connect_channel::<SystemKeystoneGetProfile>(
            consumer_id,
            &provider_id,
            SystemKeystoneGetProfile::ID,
            Transport::Grpc,
        ),
    )
    .await
    .map_err(|_| Status::deadline_exceeded("resolve Keystone timed out"))?
    .map_err(|error| Status::unavailable(format!("resolve Keystone: {error:#}")))?;
    let response = call_bounded(
        channel,
        GetProfileRequest {
            session_token: token.to_owned(),
        },
        ADMIN_RPC_TIMEOUT,
    )
    .await;
    let user = response
        .map_err(|error| {
            if error.is::<tokio::time::error::Elapsed>() {
                return Status::deadline_exceeded("Keystone profile lookup timed out");
            }
            error.downcast::<Status>().unwrap_or_else(|error| {
                Status::unavailable(format!("Keystone profile lookup failed: {error:#}"))
            })
        })?
        .user
        .filter(|user| !user.user_id.is_empty())
        .ok_or_else(|| Status::internal("Keystone returned an empty profile"))?;
    if !user.roles.iter().any(|role| role == "admin") {
        return Err(Status::permission_denied("administrator role is required"));
    }
    Ok(())
}

#[tonic::async_trait]
impl RobonixSystemSentinelCheckCall for SentinelServiceImpl {
    type CheckCallStream = tokio_stream::Once<Result<CheckCallDecision, Status>>;

    async fn check_call(
        &self,
        request: Request<tonic::Streaming<CheckCallInput>>,
    ) -> Result<Response<Self::CheckCallStream>, Status> {
        self.ensure_active()?;
        let input = tokio::time::timeout(Duration::from_secs(5), request.into_inner().message())
            .await
            .map_err(|_| Status::deadline_exceeded("missing BEFORE"))??
            .ok_or_else(|| Status::invalid_argument("missing BEFORE"))?;
        self.ensure_active()?;
        if input.timing != Timing::Before as u32
            || input.execution_id.is_empty()
            || input.plan_id.is_empty()
        {
            return Err(Status::invalid_argument(
                "expected BEFORE with execution_id and plan_id",
            ));
        }
        let call = input
            .call
            .ok_or_else(|| Status::invalid_argument("missing capability call"))?;
        if call.call_id.is_empty()
            || call.contract_id.is_empty()
            || call.provider_id.is_empty()
            || input.identity_known == input.user_id.is_empty()
            || (!input.identity_known && !input.roles.is_empty())
        {
            return Err(Status::invalid_argument("invalid call or identity"));
        }
        let context = EvaluationContext {
            identity_known: input.identity_known,
            user_id: input.identity_known.then_some(input.user_id),
            roles: input.roles,
            ..Default::default()
        };
        let decision = self.check(&call, context).await;
        self.ensure_active()?;
        let matched = !decision.rule_id.is_empty();
        let reply = CheckCallDecision {
            execution_id: input.execution_id,
            timing: input.timing,
            effect: if decision.allow {
                Effect::Allow
            } else {
                Effect::Deny
            } as u32,
            rule_ids: matched.then_some(decision.rule_id).into_iter().collect(),
            messages: matched.then_some(decision.reason).into_iter().collect(),
            ..Default::default()
        };
        Ok(Response::new(tokio_stream::once(Ok(reply))))
    }
}

#[tonic::async_trait]
impl RobonixSystemSentinelListRules for SentinelServiceImpl {
    async fn list_rules(
        &self,
        request: Request<ListRulesRequest>,
    ) -> Result<Response<ListRulesResponse>, Status> {
        self.ensure_active()?;
        require_admin(&self.atlas, &self.id, &request.into_inner().session_token).await?;
        self.ensure_active()?;
        let rules_json = self
            .runtime
            .rules_json()
            .await
            .map_err(|error| Status::internal(format!("read Sentinel rules: {error:#}")))?;
        Ok(Response::new(ListRulesResponse { rules_json }))
    }
}

#[tonic::async_trait]
impl RobonixSystemSentinelReplaceRules for SentinelServiceImpl {
    async fn replace_rules(
        &self,
        request: Request<ReplaceRulesRequest>,
    ) -> Result<Response<ReplaceRulesResponse>, Status> {
        self.ensure_active()?;
        let input = request.into_inner();
        require_admin(&self.atlas, &self.id, &input.session_token).await?;
        self.ensure_active()?;
        let rules_json = self.runtime.replace_rules(&input.rules_json).await?;
        Ok(Response::new(ReplaceRulesResponse { rules_json }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn malformed_capability_args_fail_closed_instead_of_becoming_empty_object() {
        let decision = parse_capability_args("{not-json").unwrap_err();
        assert!(!decision.allow);
        assert!(decision.indeterminate);
        assert_eq!(decision.rule_id, "invalid_args_json");
        assert!(decision.reason.contains("not valid JSON"));
    }

    #[test]
    fn fresh_soma_snapshot_preserves_boolean_false_as_typed_state() {
        let now_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos() as i64;
        let value = soma_json(SomaHealthSnapshot {
            source_ts_ns: now_ns,
            soma_ts_ns: now_ns,
            ttl_ms: 2_000,
            safety: Some(crate::pb::soma::SafetyState {
                motion_allowed: false,
                ..Default::default()
            }),
            ..Default::default()
        });

        assert_eq!(
            value.pointer("/fresh").and_then(serde_json::Value::as_bool),
            Some(true)
        );
        assert_eq!(
            value
                .pointer("/data/safety/motion_allowed")
                .and_then(serde_json::Value::as_bool),
            Some(false)
        );
    }

    #[test]
    fn stale_soma_snapshot_does_not_publish_policy_data() {
        let value = soma_json(SomaHealthSnapshot {
            source_ts_ns: 1,
            soma_ts_ns: 1,
            ttl_ms: 1,
            ..Default::default()
        });

        assert_eq!(
            value.pointer("/fresh").and_then(serde_json::Value::as_bool),
            Some(false)
        );
        assert!(value.pointer("/data").is_none());
    }

    #[tokio::test]
    async fn replacement_publishes_rules_and_context_roots_together() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("rules.json");
        let sibling = dir.path().join("rules.json.tmp");
        std::fs::write(&sibling, "unrelated").unwrap();
        let runtime = SentinelRuntime::load(path.clone(), None).unwrap();
        let previous = runtime.policy.read().await.clone();
        let rules = r#"[{"id":"deny","effect":"deny","conditions":{"context":[
            {"path":"/soma/fresh","kind":"boolean","operator":"eq","value":true}
        ]}}]"#;
        let published = runtime.replace_rules(rules).await.unwrap();
        assert_eq!(std::fs::read_to_string(sibling).unwrap(), "unrelated");
        assert!(previous.roots.is_empty());
        assert!(previous.sentinel.list_rules().is_empty());
        let current = runtime.policy.read().await.clone();
        assert!(current.roots.contains("soma"));
        assert_eq!(current.sentinel.list_rules()[0].id, "deny");

        assert!(runtime.replace_rules("not-json").await.is_err());
        assert_eq!(runtime.rules_json().await.unwrap(), published);
        assert_eq!(std::fs::read_to_string(path).unwrap(), published);
    }

    #[test]
    fn unreadable_rule_path_is_not_treated_as_missing() {
        let dir = tempfile::tempdir().unwrap();
        assert!(SentinelRuntime::load(dir.path().to_owned(), None).is_err());
    }

    #[tokio::test]
    async fn persistence_failure_is_reported_as_internal() {
        let dir = tempfile::tempdir().unwrap();
        let parent = dir.path().join("blocked");
        let runtime = SentinelRuntime::load(parent.join("rules.json"), None).unwrap();
        std::fs::write(&parent, "not a directory").unwrap();

        let error = runtime
            .replace_rules(r#"[{"id":"deny","effect":"deny","conditions":{}}]"#)
            .await
            .unwrap_err();
        assert_eq!(error.code(), tonic::Code::Internal);
        assert_eq!(runtime.rules_json().await.unwrap(), "[]");
    }
}
