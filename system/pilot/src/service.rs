// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// `RobonixSystemPilot` gRPC handler (contract `robonix/system/pilot`).

use crate::channel;
use crate::pb::contracts::{
    robonix_system_pilot_get_health_server::RobonixSystemPilotGetHealth,
    robonix_system_pilot_server::RobonixSystemPilot,
};
use crate::pb::executor::{
    SystemExecutorControlPlan, SystemExecutorExecute, SystemExecutorExecuteStream,
    SystemExecutorListActivePlans,
};
use crate::pb::keystone::{GetProfileRequest, SystemKeystoneGetProfile};
use crate::pb::module_health::{
    GetModuleHealthRequest, GetModuleHealthResponse, ModuleHealth, ModuleHealthReport,
};
use crate::pb::pilot::{
    BatchResult, PilotEvent, Plan, RtdlNodeState, SessionStatusEvent, Task, TaskStateEvent,
};
use crate::planner::{self, ExecutorConn, HistoryBudget, SessionForest};
use crate::runtime_state::{
    ActiveModelInfo, CatalogModelInfo, PilotRuntimeMeta, RuntimeCatalog, SessionRuntimeOverrides,
    SessionTelemetryState, TurnRuntimeContext, compute_context_snapshot, encode_pilot_meta,
};
use crate::tasks::TaskTable;
use crate::transcript::Transcript;
use crate::vlm::{Message, VlmClient};
use anyhow::Context;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::ChannelContract;
use robonix_atlas::pb::Transport;
use robonix_pilot::config::VlmConfig;
use robonix_scribe::{debug, error, info};
use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;
use tokio::sync::{Mutex, broadcast, mpsc, watch};
use tokio_stream::wrappers::ReceiverStream;
use tonic::{Request, Response, Status};
use uuid::Uuid;

#[derive(Clone, Copy)]
#[repr(u32)]
#[allow(dead_code)]
pub enum SessionState {
    Active = 0,    // when pilot recieved a task
    Completed = 1, // the task is completed
    Failed = 2,    // the task failed
}

// `PilotEvent` carries one of N payloads tagged by `event_kind`. proto3 lacks
// a oneof here so we keep the discriminator explicit; planner + service both
// build events through `pack`.
pub const EVT_TEXT_CHUNK: u32 = 0;
pub const EVT_PLAN: u32 = 1;
pub const EVT_BATCH_RESULT: u32 = 2;
pub const EVT_STATUS: u32 = 3;
pub const EVT_FINAL_TEXT: u32 = 4;
pub const EVT_NODE_STATE: u32 = 5;
pub const EVT_TASK_STATE: u32 = 6;
const MODULE_HEALTH_SCHEMA_VERSION: u32 = 1;
const MODULE_HEALTH_OK: u32 = 0;
const MODULE_HEALTH_TTL_MS: u32 = 5000;

#[allow(dead_code)]
pub enum PilotStreamBody {
    TextChunk(String),
    FinalText(String),
    Plan(Plan),
    BatchResult(BatchResult),
    Status(SessionStatusEvent),
    NodeState(RtdlNodeState),
    TaskState(TaskStateEvent),
}

pub fn pack(session_id: &str, body: PilotStreamBody) -> PilotEvent {
    let mut e = PilotEvent {
        session_id: session_id.to_string(),
        ..Default::default()
    };
    match body {
        PilotStreamBody::TextChunk(s) => {
            e.event_kind = EVT_TEXT_CHUNK;
            e.text_chunk = s;
        }
        PilotStreamBody::Plan(g) => {
            e.event_kind = EVT_PLAN;
            e.plan = Some(g);
        }
        PilotStreamBody::BatchResult(b) => {
            e.event_kind = EVT_BATCH_RESULT;
            e.batch_result = Some(b);
        }
        PilotStreamBody::Status(s) => {
            e.event_kind = EVT_STATUS;
            e.status = Some(s);
        }
        PilotStreamBody::FinalText(s) => {
            e.event_kind = EVT_FINAL_TEXT;
            e.final_text = s;
        }
        PilotStreamBody::NodeState(ns) => {
            e.event_kind = EVT_NODE_STATE;
            e.node_state = Some(ns);
        }
        PilotStreamBody::TaskState(ts) => {
            e.event_kind = EVT_TASK_STATE;
            e.task_state = Some(ts);
        }
    }
    e
}

/// LLM conversation history per `session_id`. Grows across turns; never
/// expired; active turns compact history against the model context window.
type Histories = Arc<Mutex<HashMap<String, Arc<Mutex<Vec<Message>>>>>>;
type TaskStates = Arc<Mutex<HashMap<String, Arc<Mutex<TaskTable>>>>>;
/// RTDL trees per `session_id`: they outlive the turn that dispatched them.
type Forests = Arc<Mutex<HashMap<String, Arc<Mutex<SessionForest>>>>>;
/// Transcript per `session_id`, kept for as long as its history.
type Transcripts = Arc<Mutex<HashMap<String, Arc<Mutex<Transcript>>>>>;

#[derive(Clone)]
struct ActiveTurnInput {
    turn_id: String,
    tx: mpsc::Sender<Task>,
    events: broadcast::Sender<Result<PilotEvent, Status>>,
    reply_generation: Arc<AtomicU64>,
}

/// Give each SubmitTask caller its own view of the active supervisor stream.
/// A caller is complete after one user-facing FinalText, while the underlying
/// supervisor and its long-running RTDL trees may remain alive for later input.
fn subscribe_turn_events(
    events: &broadcast::Sender<Result<PilotEvent, Status>>,
    reply_generation: &Arc<AtomicU64>,
) -> ReceiverStream<Result<PilotEvent, Status>> {
    let generation = reply_generation.fetch_add(1, Ordering::AcqRel) + 1;
    let reply_generation = Arc::clone(reply_generation);
    let mut subscriber = events.subscribe();
    let (tx, rx) = mpsc::channel(64);
    tokio::spawn(async move {
        loop {
            match subscriber.recv().await {
                Ok(Ok(event)) => {
                    // A newer same-session SubmitTask owns all subsequent
                    // user-facing events. Closing this stale view prevents one
                    // supervisor reply from being rendered by every historical
                    // request stream while leaving its RTDL trees untouched.
                    if reply_generation.load(Ordering::Acquire) != generation {
                        break;
                    }
                    let complete = event.event_kind == EVT_FINAL_TEXT;
                    if tx.send(Ok(event)).await.is_err() || complete {
                        break;
                    }
                }
                Ok(Err(status)) => {
                    let _ = tx.send(Err(status)).await;
                    break;
                }
                Err(broadcast::error::RecvError::Lagged(skipped)) => {
                    let _ = tx
                        .send(Err(Status::resource_exhausted(format!(
                            "Pilot event subscriber lagged by {skipped} event(s)"
                        ))))
                        .await;
                    break;
                }
                Err(broadcast::error::RecvError::Closed) => break,
            }
        }
    });
    ReceiverStream::new(rx)
}

const SEEN_TASK_IDS_PER_SESSION: usize = 256;

#[derive(Clone)]
pub struct PilotServiceImpl {
    /// Shared Atlas connection for discovery and one Channel per capability call.
    atlas: AtlasClient,
    /// Pilot instance recorded as the consumer of outbound calls.
    provider_id: String,
    /// Whether SubmitTask must authenticate through Keystone.
    require_keystone: bool,
    catalog: Arc<RuntimeCatalog>,
    session_overrides: Arc<Mutex<HashMap<String, SessionRuntimeOverrides>>>,
    session_telemetry: Arc<Mutex<HashMap<String, Arc<Mutex<SessionTelemetryState>>>>>,
    histories: Histories,
    /// The tasks of each session (see `tasks`). They survive a transport turn
    /// that pauses for user input.
    task_states: TaskStates,
    /// The RTDL trees of each session, supervised across turns.
    forests: Forests,
    transcripts: Transcripts,
    /// Per-session cancellation senders. `abort_turn` Task signals this
    /// without holding the history lock.
    term_signals: Arc<Mutex<HashMap<String, watch::Sender<bool>>>>,
    /// Per-session steer queues. A Task submitted while a turn is already
    /// running for that session is pushed here as a mid-task steer instead of
    /// starting a second turn; the running `run_turn` drains it.
    steers: Arc<Mutex<HashMap<String, ActiveTurnInput>>>,
    /// Recently accepted task ids, scoped by session. A client retry with the
    /// same id is acknowledged exactly once and never starts or steers a turn
    /// twice. The bounded queue prevents an unbounded session-lifetime set.
    seen_task_ids: Arc<Mutex<HashMap<String, VecDeque<String>>>>,
    /// Process-global RTDL plan-id counter. Executor's active table is global,
    /// so ids must be unique across sessions as well as turns.
    plan_seq: Arc<AtomicU64>,
}

impl PilotServiceImpl {
    #[allow(dead_code)]
    pub fn new(
        atlas: AtlasClient,
        provider_id: String,
        require_keystone: bool,
        vlm: VlmClient,
        history_budget: HistoryBudget,
    ) -> Self {
        let catalog = Arc::new(RuntimeCatalog::from_client(vlm, history_budget));
        Self::from_catalog(atlas, provider_id, require_keystone, catalog)
    }

    pub fn new_with_config(
        atlas: AtlasClient,
        provider_id: String,
        require_keystone: bool,
        default_vlm_cfg: VlmConfig,
        vlm: VlmClient,
        history_budget: HistoryBudget,
    ) -> Self {
        let catalog = Arc::new(RuntimeCatalog::new(default_vlm_cfg, vlm, history_budget));
        Self::from_catalog(atlas, provider_id, require_keystone, catalog)
    }

    fn from_catalog(
        atlas: AtlasClient,
        provider_id: String,
        require_keystone: bool,
        catalog: Arc<RuntimeCatalog>,
    ) -> Self {
        Self {
            atlas,
            provider_id,
            require_keystone,
            catalog,
            session_overrides: Arc::new(Mutex::new(HashMap::new())),
            session_telemetry: Arc::new(Mutex::new(HashMap::new())),
            histories: Arc::new(Mutex::new(HashMap::new())),
            task_states: Arc::new(Mutex::new(HashMap::new())),
            forests: Arc::new(Mutex::new(HashMap::new())),
            transcripts: Arc::new(Mutex::new(HashMap::new())),
            term_signals: Arc::new(Mutex::new(HashMap::new())),
            steers: Arc::new(Mutex::new(HashMap::new())),
            seen_task_ids: Arc::new(Mutex::new(HashMap::new())),
            plan_seq: Arc::new(AtomicU64::new(0)),
        }
    }

    async fn get_or_create_telemetry(&self, session_id: &str) -> Arc<Mutex<SessionTelemetryState>> {
        let mut map = self.session_telemetry.lock().await;
        map.entry(session_id.to_string())
            .or_insert_with(|| Arc::new(Mutex::new(SessionTelemetryState::default())))
            .clone()
    }

    async fn apply_session_overrides(
        &self,
        session_id: &str,
        incoming: SessionRuntimeOverrides,
    ) -> SessionRuntimeOverrides {
        let mut map = self.session_overrides.lock().await;
        let entry = map.entry(session_id.to_string()).or_default();
        entry.merge_from(incoming);
        entry.clone()
    }

    async fn authenticate_task(&self, task: &mut Task) -> Result<Option<String>, Status> {
        if task.auth_session_token.is_empty() {
            return if self.require_keystone {
                Err(Status::unauthenticated("login session is required"))
            } else {
                Ok(None)
            };
        }
        let provider =
            std::env::var("ROBONIX_KEYSTONE_PROVIDER_ID").unwrap_or_else(|_| "keystone".into());
        let channel = tokio::time::timeout(
            Duration::from_millis(250),
            channel::connect::<SystemKeystoneGetProfile>(&self.atlas, &self.provider_id, &provider),
        )
        .await
        .map_err(|_| Status::deadline_exceeded("resolve Keystone timed out"))?
        .map_err(|error| Status::unavailable(format!("resolve Keystone: {error:#}")))?;
        let response = tokio::time::timeout(
            Duration::from_secs(2),
            channel.call(GetProfileRequest {
                session_token: task.auth_session_token.clone(),
            }),
        )
        .await
        .map_err(|_| Status::deadline_exceeded("Keystone profile lookup timed out"))?
        .map_err(|error| {
            error.downcast_ref::<Status>().cloned().unwrap_or_else(|| {
                Status::unavailable(format!("Keystone profile lookup failed: {error:#}"))
            })
        })?;
        let user = response
            .user
            .ok_or_else(|| Status::internal("Keystone returned an empty user profile"))?;
        if user.user_id.is_empty() {
            return Err(Status::internal("Keystone returned an empty user id"));
        }
        let mut context = serde_json::from_str::<serde_json::Value>(&task.context_json)
            .unwrap_or_else(|_| serde_json::json!({}));
        let object = context
            .as_object_mut()
            .ok_or_else(|| Status::invalid_argument("Task.context_json must be a JSON object"))?;
        object.insert("user_id".into(), serde_json::json!(user.user_id));
        object.insert("username".into(), serde_json::json!(user.username));
        object.insert("display_name".into(), serde_json::json!(user.display_name));
        object.insert("roles".into(), serde_json::json!(user.roles));
        task.context_json = context.to_string();
        Ok(Some(user.user_id))
    }

    /// The history, task state, and transcript of a session, created on
    /// first use. A session this process has not seen yet is restored from its
    /// transcript when one exists, so a session survives a Pilot restart. The
    /// file is read off the async runtime and without holding the session maps.
    async fn get_or_create_session(
        &self,
        session_id: &str,
    ) -> (
        Arc<Mutex<Vec<Message>>>,
        Arc<Mutex<TaskTable>>,
        Arc<Mutex<Transcript>>,
        Arc<Mutex<SessionForest>>,
    ) {
        let known = self.histories.lock().await.contains_key(session_id);
        let restored = if known {
            None
        } else {
            let id = session_id.to_string();
            tokio::task::spawn_blocking(move || Transcript::restore(&id))
                .await
                .ok()
                .flatten()
        };
        let mut histories = self.histories.lock().await;
        let mut task_states = self.task_states.lock().await;
        let mut transcripts = self.transcripts.lock().await;
        let mut forests = self.forests.lock().await;
        if !histories.contains_key(session_id) {
            if let Some(restored) = &restored {
                info!(
                    "[pilot] restored session '{session_id}' from its transcript: {} messages",
                    restored.history.len()
                );
            }
            let (history, task) =
                restored.map_or((Vec::new(), TaskTable::default()), |r| (r.history, r.task));
            transcripts.insert(
                session_id.to_string(),
                Arc::new(Mutex::new(Transcript::new(session_id, &history, &task))),
            );
            histories.insert(session_id.to_string(), Arc::new(Mutex::new(history)));
            task_states.insert(session_id.to_string(), Arc::new(Mutex::new(task)));
        }
        let forest = forests
            .entry(session_id.to_string())
            .or_insert_with(|| Arc::new(Mutex::new(SessionForest::default())))
            .clone();
        (
            histories[session_id].clone(),
            task_states[session_id].clone(),
            transcripts[session_id].clone(),
            forest,
        )
    }

    /// Cancel the trees a session left running when no turn is active. A turn
    /// that holds the forest is stopped through its own cancel signal instead.
    async fn kill_idle_trees(&self, session_id: &str, token: &str) -> usize {
        let Some(forest) = self.forests.lock().await.get(session_id).cloned() else {
            return 0;
        };
        let Ok(mut forest) = forest.try_lock() else {
            return 0;
        };
        match build_executor_conn(self.atlas.clone(), &self.provider_id, token).await {
            Ok(mut executor) => forest.cancel_running(&mut executor).await,
            Err(error) => {
                error!("[pilot] cannot reach Executor to stop session {session_id}: {error:#}");
                0
            }
        }
    }

    async fn accept_task_id_once(&self, session_id: &str, task_id: &str) -> bool {
        if task_id.is_empty() {
            return true;
        }
        let mut sessions = self.seen_task_ids.lock().await;
        let ids = sessions.entry(session_id.to_string()).or_default();
        if ids.iter().any(|seen| seen == task_id) {
            return false;
        }
        ids.push_back(task_id.to_string());
        while ids.len() > SEEN_TASK_IDS_PER_SESSION {
            ids.pop_front();
        }
        true
    }
}

fn task_context(task: &Task) -> Option<serde_json::Value> {
    let raw = task.context_json.trim();
    if raw.is_empty() {
        return None;
    }
    serde_json::from_str(raw).ok()
}

fn task_is_abort_turn(task: &Task) -> bool {
    task_context(task)
        .and_then(|v| v.get("abort_turn").and_then(|x| x.as_bool()))
        .unwrap_or(false)
}

/// Extract an optional per-turn `reasoning_effort` override from `Task.context_json`.
///
/// Returns `None` when the caller wants Pilot's configured default (`auto`/`default`/absent),
/// or `Some(Some(value))` for an explicit effort level (`none`, `minimal`, `low`, `medium`, `high`, `max`).
pub(crate) fn task_pilot_control(task: &Task) -> Option<String> {
    task_context(task)
        .and_then(|v| {
            v.get("pilot_control")
                .and_then(|x| x.as_str())
                .map(str::trim)
                .map(str::to_ascii_lowercase)
        })
        .filter(|s| !s.is_empty())
}

pub(crate) fn task_wants_telemetry(task: &Task) -> bool {
    task_context(task)
        .and_then(|v| v.get("pilot_telemetry").and_then(|x| x.as_bool()))
        .unwrap_or(false)
}

#[cfg(test)]
pub(crate) fn task_reasoning_effort(task: &Task) -> Option<Option<String>> {
    let ctx = task_context(task)?;
    if let Some(raw) = ctx.get("reasoning_effort").and_then(|x| x.as_str()) {
        let normalized = raw.trim().to_ascii_lowercase();
        return match normalized.as_str() {
            "" | "auto" | "default" => None,
            "off" | "none" => Some(Some("none".to_string())),
            "minimal" | "low" | "medium" | "high" | "max" => Some(Some(normalized)),
            _ => None,
        };
    }
    if ctx.get("thinking").and_then(|x| x.as_bool()) == Some(false) {
        return Some(Some("none".to_string()));
    }
    None
}

pub(crate) fn task_runtime_overrides(task: &Task) -> SessionRuntimeOverrides {
    let Some(ctx) = task_context(task) else {
        return SessionRuntimeOverrides::default();
    };
    let model_id = ctx
        .get("model_id")
        .and_then(|x| x.as_str())
        .map(str::trim)
        .map(str::to_string);
    let reasoning_effort = if let Some(raw) = ctx.get("reasoning_effort").and_then(|x| x.as_str()) {
        let normalized = raw.trim().to_ascii_lowercase();
        match normalized.as_str() {
            "" | "auto" | "default" => Some(None),
            "off" | "none" => Some(Some("none".to_string())),
            "minimal" | "low" | "medium" | "high" | "max" => Some(Some(normalized)),
            _ => None,
        }
    } else if ctx.get("thinking").and_then(|x| x.as_bool()) == Some(false) {
        Some(Some("none".to_string()))
    } else {
        None
    };
    let temperature = match ctx.get("temperature") {
        Some(serde_json::Value::Null) => Some(None),
        Some(val) => val
            .as_f64()
            .filter(|v| v.is_finite() && (0.0..=2.0).contains(v))
            .map(|v| Some(v as f32)),
        None => None,
    };
    let max_tokens = match ctx.get("max_tokens") {
        Some(serde_json::Value::Null) => Some(None),
        Some(val) => val
            .as_u64()
            .filter(|&v| (256..=131_072).contains(&v))
            .map(|v| Some(v as u32)),
        None => None,
    };
    SessionRuntimeOverrides {
        model_id,
        reasoning_effort,
        temperature,
        max_tokens,
    }
}

fn task_is_steer(task: &Task) -> bool {
    task_context(task).is_some_and(|v| {
        v.get("steer").and_then(|x| x.as_bool()).unwrap_or(false)
            || v.get("interaction_mode").and_then(|x| x.as_str()) == Some("steer")
    })
}

fn expected_turn_id(task: &Task) -> Option<String> {
    task_context(task).and_then(|v| {
        v.get("expected_turn_id")
            .and_then(|x| x.as_str())
            .filter(|id| !id.is_empty())
            .map(str::to_string)
    })
}

fn strict_expected_turn(task: &Task) -> bool {
    task_context(task)
        .and_then(|value| {
            value
                .get("strict_expected_turn")
                .and_then(|field| field.as_bool())
        })
        .unwrap_or(false)
}

#[tonic::async_trait]
impl RobonixSystemPilot for PilotServiceImpl {
    type SubmitTaskStream = ReceiverStream<Result<PilotEvent, Status>>;

    async fn submit_task(
        &self,
        request: Request<Task>,
    ) -> Result<Response<Self::SubmitTaskStream>, Status> {
        let mut task = request.into_inner();
        let owner = self.authenticate_task(&mut task).await?;

        if task.session_id.is_empty() {
            task.session_id = Uuid::new_v4().to_string();
        }
        let session_id = task.session_id.clone();
        let allowed = tokio::task::spawn_blocking(move || {
            Transcript::authorize(&session_id, owner.as_deref())
        })
        .await
        .map_err(|_| Status::internal("session ownership check interrupted"))?
        .map_err(|error| {
            error!("[pilot] cannot check session ownership: {error}");
            Status::unavailable("cannot check Pilot session ownership")
        })?;
        if !allowed {
            return Err(Status::permission_denied(
                "Pilot session belongs to another account",
            ));
        }
        if task.task_id.is_empty() {
            task.task_id = Uuid::new_v4().to_string();
        }

        if !self
            .accept_task_id_once(&task.session_id, &task.task_id)
            .await
        {
            debug!(
                "[pilot] duplicate task ignored session={} task_id={}",
                task.session_id, task.task_id
            );
            let (_tx, rx) = tokio::sync::mpsc::channel::<Result<PilotEvent, Status>>(1);
            return Ok(Response::new(ReceiverStream::new(rx)));
        }

        if task_is_abort_turn(&task) {
            let id = task.session_id.clone();
            let turn_signaled = if let Some(tx) = self.term_signals.lock().await.get(&id) {
                tx.send_if_modified(|interrupted| {
                    if *interrupted {
                        false
                    } else {
                        *interrupted = true;
                        true
                    }
                })
            } else {
                false
            };
            // With no turn running, the session's trees may still be: stop them here.
            let stopped = if turn_signaled {
                0
            } else {
                self.kill_idle_trees(&id, &task.auth_session_token).await
            };
            debug!(
                "[pilot] session-scoped stop session {id} (turn_signaled={turn_signaled}, idle_plans_stopped={stopped})"
            );
            let (tx, rx) = tokio::sync::mpsc::channel::<Result<PilotEvent, Status>>(1);
            let message = if turn_signaled {
                "stop requested for this session; its active RTDL plans are being cancelled"
                    .to_string()
            } else if stopped > 0 {
                format!(
                    "stop requested for this session; {stopped} RTDL plan(s) left running by earlier turns are being cancelled"
                )
            } else {
                "no active turn or running plan exists for this session".to_string()
            };
            let _ = tx
                .send(Ok(pack(
                    &id,
                    PilotStreamBody::Status(SessionStatusEvent {
                        session_id: id.clone(),
                        state: SessionState::Completed as u32,
                        message,
                    }),
                )))
                .await;
            return Ok(Response::new(ReceiverStream::new(rx)));
        }

        if let Some(control) = task_pilot_control(&task) {
            let id = task.session_id.clone();
            let incoming_overrides = task_runtime_overrides(&task);
            let overrides = self.apply_session_overrides(&id, incoming_overrides).await;
            let (vlm, history_budget, active_model) = self
                .catalog
                .resolve_for_session(&overrides)
                .await
                .map_err(|e| Status::invalid_argument(format!("{e:#}")))?;
            let available_models = self.catalog.list_models();
            let telemetry_arc = self.get_or_create_telemetry(&id).await;
            let (history_arc, task_state_arc, transcript_arc, _) =
                self.get_or_create_session(&id).await;

            match control.as_str() {
                "inspect" | "set_config" => {
                    let meta = build_inspect_runtime_meta(
                        &history_arc,
                        &task_state_arc,
                        &telemetry_arc,
                        &history_budget,
                        active_model,
                        available_models,
                    )
                    .await;
                    let (tx, rx) = tokio::sync::mpsc::channel::<Result<PilotEvent, Status>>(2);
                    let _ = tx
                        .send(Ok(pack(
                            &id,
                            PilotStreamBody::Status(SessionStatusEvent {
                                session_id: id.clone(),
                                state: SessionState::Completed as u32,
                                message: encode_pilot_meta(&meta),
                            }),
                        )))
                        .await;
                    return Ok(Response::new(ReceiverStream::new(rx)));
                }
                "compact" => {
                    let (tx, rx) = tokio::sync::mpsc::channel::<Result<PilotEvent, Status>>(16);
                    tokio::spawn(async move {
                        let mut history = history_arc.lock().await;
                        let tasks = task_state_arc.lock().await;
                        let mut transcript = transcript_arc.lock().await;
                        let sections = telemetry_arc.lock().await.last_sections.clone();
                        let non_history = sections
                            .system_prompt
                            .saturating_add(sections.capabilities)
                            .saturating_add(sections.robot_state)
                            .saturating_add(sections.task_board);
                        let rt = TurnRuntimeContext {
                            active_model: active_model.clone(),
                            available_models: available_models.clone(),
                            telemetry: Arc::clone(&telemetry_arc),
                            emit_telemetry: true,
                        };
                        match planner::compact_history_with_telemetry(
                            &mut history,
                            &vlm,
                            &history_budget,
                            non_history,
                            0,
                            &mut transcript,
                            &tasks,
                            true,
                            "manual",
                            &sections,
                            Some(&rt),
                            &id,
                            Some(&tx),
                        )
                        .await
                        {
                            Ok(true) => {
                                let _ = tx
                                    .send(Ok(pack(
                                        &id,
                                        PilotStreamBody::Status(SessionStatusEvent {
                                            session_id: id.clone(),
                                            state: SessionState::Completed as u32,
                                            message: String::new(),
                                        }),
                                    )))
                                    .await;
                            }
                            Ok(false) => {
                                let mut st = telemetry_arc.lock().await;
                                let snap = compute_context_snapshot(
                                    &history,
                                    &tasks,
                                    &history_budget,
                                    &sections,
                                    &st,
                                    "idle",
                                );
                                st.context = snap.clone();
                                let meta = PilotRuntimeMeta {
                                    kind: "pilot_runtime".to_string(),
                                    model: active_model,
                                    available_models,
                                    context: snap,
                                    telemetry: st.metrics.clone(),
                                };
                                drop(st);
                                let _ = tx
                                    .send(Ok(pack(
                                        &id,
                                        PilotStreamBody::Status(SessionStatusEvent {
                                            session_id: id.clone(),
                                            state: SessionState::Active as u32,
                                            message: encode_pilot_meta(&meta),
                                        }),
                                    )))
                                    .await;
                                let _ = tx
                                    .send(Ok(pack(
                                        &id,
                                        PilotStreamBody::Status(SessionStatusEvent {
                                            session_id: id.clone(),
                                            state: SessionState::Completed as u32,
                                            message: "Conversation history is already compact; nothing to compact.".to_string(),
                                        }),
                                    )))
                                    .await;
                            }
                            Err(e) => {
                                let _ = tx
                                    .send(Err(Status::internal(format!(
                                        "Manual context compaction failed: {e:#}"
                                    ))))
                                    .await;
                            }
                        }
                    });
                    return Ok(Response::new(ReceiverStream::new(rx)));
                }
                other => {
                    return Err(Status::invalid_argument(format!(
                        "unsupported pilot_control action '{other}'"
                    )));
                }
            }
        }

        // Decide — under a single `steers` lock — whether this task is a mid-task
        // steer for an already-live turn or the start of a new turn. Doing the
        // check and the registration atomically prevents a check-then-insert race
        // where two near-simultaneous submits for one session both start a turn.
        let (steer_tx, steer_rx) = mpsc::channel::<Task>(32);
        let (candidate_events, _) = broadcast::channel(128);
        let candidate_reply_generation = Arc::new(AtomicU64::new(0));
        let explicit_steer = task_is_steer(&task);
        let expected_turn = expected_turn_id(&task);
        let existing_turn = {
            let mut steers = self.steers.lock().await;
            match steers.get(&task.session_id) {
                Some(existing) => Some(existing.clone()),
                None => {
                    if explicit_steer {
                        debug!(
                            "[pilot] steer for session {} has no active turn; starting a new turn",
                            task.session_id
                        );
                    }
                    steers.insert(
                        task.session_id.clone(),
                        ActiveTurnInput {
                            turn_id: task.task_id.clone(),
                            tx: steer_tx.clone(),
                            events: candidate_events.clone(),
                            reply_generation: Arc::clone(&candidate_reply_generation),
                        },
                    );
                    None
                }
            }
        };
        if let Some(existing) = existing_turn {
            if let Some(expected) = expected_turn
                && expected != existing.turn_id
            {
                if strict_expected_turn(&task) {
                    return Err(Status::failed_precondition(format!(
                        "steer expected turn {expected}, but active turn is {}",
                        existing.turn_id
                    )));
                }
                debug!(
                    "[pilot] accepting same-session steer with stale expected turn {} (active={})",
                    expected, existing.turn_id
                );
            }
            // A turn is already live: every new same-session task is a steer of
            // that supervisor. Subscribe before queueing it so this caller sees
            // the response produced for its input instead of receiving an empty
            // stream and being forced to stop the background plan.
            let id = task.session_id.clone();
            let rx = subscribe_turn_events(&existing.events, &existing.reply_generation);
            let ok = existing.tx.send(task).await.is_ok();
            debug!("[pilot] steer task for session {id} (queued={ok})");
            if !ok {
                return Err(Status::unavailable(
                    "active Pilot turn stopped before steer was queued",
                ));
            }
            return Ok(Response::new(rx));
        }

        let (history_arc, task_state_arc, transcript_arc, forest_arc) =
            self.get_or_create_session(&task.session_id).await;
        let plan_seq = Arc::clone(&self.plan_seq);
        // what is tokio's tx and rx:
        // https://docs.rs/tokio/latest/tokio/sync/mpsc/struct.Sender.html
        // https://tokio.rs/tokio/tutorial/channels
        // MPSC: Multiple Producer Single Consumer
        let (tx, mut internal_rx) = tokio::sync::mpsc::channel::<Result<PilotEvent, Status>>(64);
        let rx = subscribe_turn_events(&candidate_events, &candidate_reply_generation);
        let relay_events = candidate_events.clone();
        tokio::spawn(async move {
            while let Some(item) = internal_rx.recv().await {
                let _ = relay_events.send(item);
            }
        });
        let atlas = self.atlas.clone();
        let provider_id = self.provider_id.clone();
        let session_id = task.session_id.clone();
        let incoming_overrides = task_runtime_overrides(&task);
        let overrides = self
            .apply_session_overrides(&session_id, incoming_overrides)
            .await;
        let (vlm, history_budget, active_model) =
            match self.catalog.resolve_for_session(&overrides).await {
                Ok(resolved) => resolved,
                Err(e) => {
                    self.steers.lock().await.remove(&session_id);
                    return Err(Status::invalid_argument(format!("{e:#}")));
                }
            };
        let available_models = self.catalog.list_models();
        let telemetry_arc = self.get_or_create_telemetry(&session_id).await;
        let emit_telemetry = task_wants_telemetry(&task);
        let term_signals = Arc::clone(&self.term_signals);
        let steers = Arc::clone(&self.steers);

        let (cancel_tx, term_signal) = watch::channel(false);
        term_signals
            .lock()
            .await
            .insert(session_id.clone(), cancel_tx);
        // `steer_tx`/`steer_rx` were created above; the sender is already
        // registered in `self.steers` under the atomic check, and `steer_rx`
        // moves into the turn below to drain mid-task steers.

        tokio::spawn(async move {
            let _ = tx
                .send(Ok(pack(
                    &session_id,
                    PilotStreamBody::Status(SessionStatusEvent {
                        session_id: session_id.clone(),
                        state: SessionState::Active as u32,
                        message: format!("turn_id={}", task.task_id),
                    }),
                )))
                .await;

            let mut atlas_for_turn = atlas.clone();
            let mut executor =
                match build_executor_conn(atlas, &provider_id, &task.auth_session_token).await {
                    Ok(e) => e,
                    Err(e) => {
                        let _ = tx
                            .send(Err(Status::unavailable(format!(
                                "cannot reach Executor via atlas: {e:#}"
                            ))))
                            .await;
                        term_signals.lock().await.remove(&session_id);
                        steers.lock().await.remove(&session_id);
                        return;
                    }
                };

            let mut history = history_arc.lock().await;
            let mut tasks = task_state_arc.lock().await;
            let mut transcript = transcript_arc.lock().await;
            let mut forest = forest_arc.lock().await;
            let runtime_ctx = TurnRuntimeContext {
                active_model,
                available_models,
                telemetry: telemetry_arc,
                emit_telemetry,
            };
            let result = planner::run_turn_with_runtime(
                &task,
                &mut history,
                &mut tasks,
                &mut forest,
                &vlm,
                &mut executor,
                &mut atlas_for_turn,
                &provider_id,
                &tx,
                term_signal,
                steer_rx,
                plan_seq,
                &history_budget,
                &mut transcript,
                Some(runtime_ctx),
            )
            .await;
            // Every exit, including errors and interrupts, archives the turn.
            let archive_result = transcript.record(&history, &tasks);
            if let Err(error) = &archive_result {
                error!("[pilot] final archive failed for session '{session_id}': {error}");
                forest.cancel_running(&mut executor).await;
            }
            let result = result.and_then(|()| archive_result.map_err(anyhow::Error::from));
            if let Err(e) = result {
                error!("[pilot] turn error for session '{session_id}': {e:#}");
                let _ = tx.send(Err(turn_error_to_status(&e))).await;
            }

            term_signals.lock().await.remove(&session_id);
            steers.lock().await.remove(&session_id);
        });

        Ok(Response::new(rx))
    }
}

/// Build a runtime inspection payload without blocking on active-turn locks.
///
/// While a turn is running it holds `history` and `task_state` for the entire
/// turn and refreshes `telemetry.context` on every round. Falling back to the
/// latest cached telemetry snapshot when those locks are busy prevents client
/// inspection requests from hitting `DEADLINE_EXCEEDED` mid-stream.
async fn build_inspect_runtime_meta(
    history_arc: &Arc<Mutex<Vec<Message>>>,
    task_state_arc: &Arc<Mutex<TaskTable>>,
    telemetry_arc: &Arc<Mutex<SessionTelemetryState>>,
    history_budget: &HistoryBudget,
    active_model: ActiveModelInfo,
    available_models: Vec<CatalogModelInfo>,
) -> PilotRuntimeMeta {
    let (snap, metrics) = match (history_arc.try_lock(), task_state_arc.try_lock()) {
        (Ok(history), Ok(tasks)) => {
            let mut st = telemetry_arc.lock().await;
            let sections = st.last_sections.clone();
            let snap =
                compute_context_snapshot(&history, &tasks, history_budget, &sections, &st, "idle");
            st.context = snap.clone();
            (snap, st.metrics.clone())
        }
        _ => {
            let st = telemetry_arc.lock().await;
            let mut snap = st.context.clone();
            if snap.window_tokens.is_none()
                && let Some(limit) = history_budget.context_window_tokens
            {
                snap.window_tokens = Some(limit);
                snap.window_source = history_budget.context_window_source.to_string();
            }
            (snap, st.metrics.clone())
        }
    };
    PilotRuntimeMeta {
        kind: "pilot_runtime".to_string(),
        model: active_model,
        available_models,
        context: snap,
        telemetry: metrics,
    }
}

#[allow(dead_code)]
pub(crate) fn model_open_status(error: &anyhow::Error, retries: usize) -> Status {
    model_open_status_for_model(error, retries, "")
}

pub(crate) fn model_open_status_for_model(
    error: &anyhow::Error,
    retries: usize,
    model_name: &str,
) -> Status {
    use tonic::Code;
    let status = turn_error_to_status(error);
    let advice = match status.code() {
        Code::Unauthenticated | Code::PermissionDenied => {
            "Check API credentials and permissions, or switch to another configured model."
        }
        Code::InvalidArgument => {
            "Check the selected model name and request settings, or switch models in the composer."
        }
        Code::ResourceExhausted => {
            "Wait briefly for the rate limit to reset or switch to another model in the composer."
        }
        _ => "Check the connection and model service, or switch models in the composer.",
    };
    let model_tag = if model_name.trim().is_empty() {
        String::new()
    } else {
        format!(" [model={}]", model_name.trim())
    };
    Status::new(
        status.code(),
        format!(
            "{}{model_tag} ({retries} retries). {advice}",
            status.message()
        ),
    )
}

// Keep provider bodies, URLs and arbitrary error contexts out of the RPC.
fn turn_error_to_status(error: &anyhow::Error) -> Status {
    use tonic::Code;
    if let Some(status) = error
        .chain()
        .find_map(|cause| cause.downcast_ref::<Status>())
    {
        return status.clone();
    }
    if let Some(status) = error.downcast_ref::<reqwest::StatusCode>() {
        let code = match status.as_u16() {
            400 | 422 => Code::InvalidArgument,
            401 => Code::Unauthenticated,
            403 => Code::PermissionDenied,
            408 | 504 => Code::DeadlineExceeded,
            429 => Code::ResourceExhausted,
            500..=599 => Code::Unavailable,
            _ => Code::Internal,
        };
        return Status::new(code, format!("open VLM chat stream: HTTP {status}"));
    }
    if let Some(req) = error
        .chain()
        .find_map(|cause| cause.downcast_ref::<reqwest::Error>())
    {
        if req.is_timeout() {
            return Status::deadline_exceeded("VLM request timed out");
        }
        if req.is_builder() {
            return Status::invalid_argument("Invalid model request");
        }
        if req.is_connect() || req.is_body() || req.is_request() {
            return Status::unavailable("Could not connect to the model");
        }
    }
    let detail = format!("{error:#}").to_ascii_lowercase();
    if detail.contains("context length exceeded") || detail.contains("maximum context length") {
        return Status::resource_exhausted("VLM context window exceeded");
    }
    if detail.contains("output length limit") || detail.contains("output limit") {
        return Status::unavailable("VLM output limit reached");
    }
    if detail.contains("truncated json response") || detail.contains("vlm stream chunk error") {
        return Status::unavailable("VLM response incomplete");
    }
    if let Some((_, rest)) = detail.split_once("no response within ")
        && let Some((seconds, _)) = rest.split_once('s')
        && seconds.len() <= 12
        && seconds.parse::<f64>().is_ok_and(f64::is_finite)
    {
        return Status::deadline_exceeded(format!(
            "open VLM chat stream: no response within {seconds}s"
        ));
    }
    if detail.contains("vlm stream idle timeout") {
        return Status::deadline_exceeded("VLM stream idle timeout");
    }
    if detail.contains("timed out") {
        return Status::deadline_exceeded("Request timed out");
    }
    if detail.contains("atlas offline") {
        return Status::unavailable("Atlas offline");
    }
    if [
        "executor eof",
        "executor transport failed",
        "cannot reach executor",
    ]
    .iter()
    .any(|name| detail.contains(name))
    {
        return Status::unavailable("Cannot reach Executor");
    }
    if detail.contains("tool_calls in rtdl mode") {
        return Status::internal("tool_calls in RTDL mode");
    }
    if detail.contains("rtdl") || detail.contains("incremental plan mismatch") {
        return Status::internal("RTDL validation failed");
    }
    Status::internal("Pilot task failed")
}

#[tonic::async_trait]
impl RobonixSystemPilotGetHealth for PilotServiceImpl {
    async fn get_module_health(
        &self,
        _request: Request<GetModuleHealthRequest>,
    ) -> Result<Response<GetModuleHealthResponse>, Status> {
        Ok(Response::new(GetModuleHealthResponse {
            report: Some(pilot_health_report(&self.provider_id)),
        }))
    }
}

fn pilot_health_report(provider_id: &str) -> ModuleHealthReport {
    ModuleHealthReport {
        schema_version: MODULE_HEALTH_SCHEMA_VERSION,
        module: Some(ModuleHealth {
            module_key: String::new(),
            module_id: "pilot".to_string(),
            provider_id: provider_id.to_string(),
            health: MODULE_HEALTH_OK,
            state: "active".to_string(),
            reason_code: "OK".to_string(),
            detail: "pilot serving".to_string(),
            source: String::new(),
            received_ts_ns: 0,
            ttl_ms: MODULE_HEALTH_TTL_MS,
        }),
    }
}

async fn build_executor_conn(
    mut atlas: AtlasClient,
    consumer_id: &str,
    auth_session_token: &str,
) -> anyhow::Result<ExecutorConn> {
    let provider_id = if auth_session_token.is_empty() {
        channel::discover::<SystemExecutorExecute>(&mut atlas).await?
    } else {
        std::env::var("ROBONIX_EXECUTOR_PROVIDER_ID")
            .unwrap_or_else(|_| "executor".into())
            .trim()
            .to_owned()
    };
    let provider = atlas
        .query_capabilities(&provider_id, "", Transport::Grpc)
        .await?
        .into_iter()
        .find(|provider| provider.id == provider_id)
        .with_context(|| format!("Executor '{provider_id}' is not registered"))?;
    for contract in [
        SystemExecutorExecute::ID,
        SystemExecutorControlPlan::ID,
        SystemExecutorListActivePlans::ID,
        SystemExecutorExecuteStream::ID,
    ] {
        anyhow::ensure!(
            provider
                .capabilities
                .iter()
                .any(|cap| cap.contract_id == contract),
            "Executor '{provider_id}' does not offer '{contract}' over gRPC"
        );
    }
    Ok(ExecutorConn {
        atlas,
        consumer_id: consumer_id.to_owned(),
        provider_id,
        registration_id: provider.registration_id,
        auth_session_token: auth_session_token.to_owned(),
        channels: Default::default(),
    })
}

#[cfg(test)]
mod tests {
    use super::{
        EVT_FINAL_TEXT, EVT_STATUS, MODULE_HEALTH_OK, MODULE_HEALTH_SCHEMA_VERSION,
        MODULE_HEALTH_TTL_MS, expected_turn_id, pilot_health_report, strict_expected_turn,
        subscribe_turn_events, task_is_abort_turn, task_is_steer, task_reasoning_effort,
    };
    use crate::pb::pilot::{PilotEvent, Task};
    use tokio_stream::StreamExt;

    fn task(ctx: &str) -> Task {
        Task {
            task_id: "t".into(),
            session_id: "s".into(),
            source: 0,
            text: String::new(),
            audio_data: Vec::new(),
            context_json: ctx.into(),
            timestamp_ms: 0,
            auth_session_token: String::new(),
        }
    }

    #[test]
    fn pilot_health_report_uses_minimal_module_health_v1_fields() {
        let report = pilot_health_report("pilot");
        assert_eq!(report.schema_version, MODULE_HEALTH_SCHEMA_VERSION);

        let module = report.module.expect("module health");
        assert_eq!(module.module_id, "pilot");
        assert_eq!(module.provider_id, "pilot");
        assert_eq!(module.health, MODULE_HEALTH_OK);
        assert_eq!(module.state, "active");
        assert_eq!(module.reason_code, "OK");
        assert_eq!(module.detail, "pilot serving");
        assert_eq!(module.ttl_ms, MODULE_HEALTH_TTL_MS);

        assert!(module.module_key.is_empty());
        assert!(module.source.is_empty());
        assert_eq!(module.received_ts_ns, 0);
    }

    #[test]
    fn abort_turn_detected() {
        assert!(task_is_abort_turn(&task(r#"{"abort_turn":true}"#)));
        assert!(!task_is_abort_turn(&task(r#"{"abort_turn":false}"#)));
        assert!(!task_is_abort_turn(&task(r#"{"foo":1}"#)));
        assert!(!task_is_abort_turn(&task("")));
        assert!(!task_is_abort_turn(&task("not json")));
    }

    #[test]
    fn explicit_steer_and_expected_turn_are_parsed() {
        let value = task(r#"{"interaction_mode":"steer","expected_turn_id":"turn-7"}"#);
        assert!(task_is_steer(&value));
        assert_eq!(expected_turn_id(&value).as_deref(), Some("turn-7"));
        assert!(!strict_expected_turn(&value));
        assert!(strict_expected_turn(&task(
            r#"{"expected_turn_id":"turn-7","strict_expected_turn":true}"#
        )));
        assert!(task_is_steer(&task(r#"{"steer":true}"#)));
        assert!(!task_is_steer(&task(r#"{"interaction_mode":"task"}"#)));
    }

    #[tokio::test]
    async fn submit_subscriber_closes_at_its_final_text_boundary() {
        let (events, _) = tokio::sync::broadcast::channel(8);
        let generation = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
        let mut stream = subscribe_turn_events(&events, &generation);
        events
            .send(Ok(PilotEvent {
                event_kind: EVT_STATUS,
                ..Default::default()
            }))
            .unwrap();
        events
            .send(Ok(PilotEvent {
                event_kind: EVT_FINAL_TEXT,
                final_text: "still running".into(),
                ..Default::default()
            }))
            .unwrap();
        events
            .send(Ok(PilotEvent {
                event_kind: EVT_STATUS,
                ..Default::default()
            }))
            .unwrap();

        assert_eq!(stream.next().await.unwrap().unwrap().event_kind, EVT_STATUS);
        let final_event = stream.next().await.unwrap().unwrap();
        assert_eq!(final_event.event_kind, EVT_FINAL_TEXT);
        assert_eq!(final_event.final_text, "still running");
        assert!(stream.next().await.is_none());
    }

    #[tokio::test]
    async fn newest_submit_subscriber_exclusively_owns_future_replies() {
        let (events, _) = tokio::sync::broadcast::channel(8);
        let generation = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
        let mut stale = subscribe_turn_events(&events, &generation);
        let mut current = subscribe_turn_events(&events, &generation);

        events
            .send(Ok(PilotEvent {
                event_kind: EVT_FINAL_TEXT,
                final_text: "one reply".into(),
                ..Default::default()
            }))
            .unwrap();

        assert!(stale.next().await.is_none());
        let final_event = current.next().await.unwrap().unwrap();
        assert_eq!(final_event.event_kind, EVT_FINAL_TEXT);
        assert_eq!(final_event.final_text, "one reply");
        assert!(current.next().await.is_none());
    }

    #[tokio::test]
    async fn subscribe_turn_events_preserves_non_internal_status() {
        let (events, _) = tokio::sync::broadcast::channel(8);
        let generation = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
        let mut stream = subscribe_turn_events(&events, &generation);

        events
            .send(Err(tonic::Status::deadline_exceeded(
                "open VLM chat stream: no response within 30.0s",
            )))
            .unwrap();

        let status = stream
            .next()
            .await
            .expect("error item")
            .expect_err("expected status");
        assert_eq!(status.code(), tonic::Code::DeadlineExceeded);
        assert!(status.message().contains("no response within 30.0s"));
    }

    fn assert_incomplete_response(error: anyhow::Error) {
        let status = super::turn_error_to_status(&error);
        assert_eq!(status.code(), tonic::Code::Unavailable);
        assert_eq!(status.message(), "VLM response incomplete");
    }

    #[test]
    fn model_open_errors_preserve_codes_and_hide_provider_details() {
        for (status, code, count, advice) in [
            (
                reqwest::StatusCode::UNAUTHORIZED,
                tonic::Code::Unauthenticated,
                0,
                "credentials",
            ),
            (
                reqwest::StatusCode::TOO_MANY_REQUESTS,
                tonic::Code::ResourceExhausted,
                3,
                "rate limit",
            ),
            (
                reqwest::StatusCode::BAD_GATEWAY,
                tonic::Code::Unavailable,
                3,
                "connection",
            ),
        ] {
            let error = anyhow::anyhow!("private").context(status);
            let result = super::model_open_status(&error, count);
            assert_eq!(result.code(), code);
            assert!(result.message().contains(advice));
            assert!(result.message().contains(&format!("{count} retries")));
            assert!(!result.message().contains("private"));
        }
    }

    #[test]
    fn turn_error_to_status_reports_truncated_json() {
        let error = anyhow::anyhow!("truncated JSON response").context("after 2 retries");
        assert_incomplete_response(error);
    }

    #[test]
    fn turn_error_to_status_reports_interrupted_stream() {
        let error = anyhow::anyhow!("VLM stream chunk error: private connection details");
        assert_incomplete_response(error);
    }

    #[test]
    fn turn_error_to_status_maps_codes_without_exposing_context() {
        let timeout_err =
            anyhow::anyhow!("open VLM chat stream: no response within 45.0s").context("plan turn");
        let timeout_status = super::turn_error_to_status(&timeout_err);
        assert_eq!(timeout_status.code(), tonic::Code::DeadlineExceeded);
        assert!(!timeout_status.message().contains("plan turn"));
        assert!(
            timeout_status
                .message()
                .contains("no response within 45.0s")
        );

        let rate_limit_err = anyhow::anyhow!("private")
            .context(reqwest::StatusCode::TOO_MANY_REQUESTS)
            .context("plan");
        assert_eq!(
            super::turn_error_to_status(&rate_limit_err).code(),
            tonic::Code::ResourceExhausted
        );

        let auth_err = anyhow::anyhow!("private").context(reqwest::StatusCode::UNAUTHORIZED);
        assert_eq!(
            super::turn_error_to_status(&auth_err).code(),
            tonic::Code::Unauthenticated
        );

        let executor_err =
            anyhow::anyhow!("Executor EOF during generation").context("supervisor failed");
        let executor_status = super::turn_error_to_status(&executor_err);
        assert_eq!(executor_status.code(), tonic::Code::Unavailable);
        assert!(executor_status.message().contains("Cannot reach Executor"));

        let wrapped_status =
            anyhow::Error::new(tonic::Status::unavailable("Atlas offline")).context("stream node");
        let preserved = super::turn_error_to_status(&wrapped_status);
        assert_eq!(preserved.code(), tonic::Code::Unavailable);
        assert!(preserved.message().contains("Atlas offline"));
    }
    #[test]
    fn task_reasoning_effort_reads_dynamic_overrides() {
        assert_eq!(task_reasoning_effort(&task("")), None);
        assert_eq!(
            task_reasoning_effort(&task(r#"{"reasoning_effort":"auto"}"#)),
            None
        );
        assert_eq!(
            task_reasoning_effort(&task(r#"{"reasoning_effort":"off"}"#)),
            Some(Some("none".into()))
        );
        assert_eq!(
            task_reasoning_effort(&task(r#"{"reasoning_effort":"low"}"#)),
            Some(Some("low".into()))
        );
        assert_eq!(
            task_reasoning_effort(&task(r#"{"reasoning_effort":"HIGH"}"#)),
            Some(Some("high".into()))
        );
        assert_eq!(
            task_reasoning_effort(&task(r#"{"thinking":false}"#)),
            Some(Some("none".into()))
        );
        assert_eq!(
            task_reasoning_effort(&task(r#"{"reasoning_effort":"bogus"}"#)),
            None
        );
    }

    #[test]
    fn pilot_control_and_runtime_overrides_are_parsed() {
        let ctrl = task(
            r#"{"pilot_control":"inspect","pilot_telemetry":true,"model_id":"deepseek-v4-pro","reasoning_effort":"low","temperature":0.3,"max_tokens":4096}"#,
        );
        assert_eq!(super::task_pilot_control(&ctrl).as_deref(), Some("inspect"));
        assert!(super::task_wants_telemetry(&ctrl));
        let ov = super::task_runtime_overrides(&ctrl);
        assert_eq!(ov.model_id.as_deref(), Some("deepseek-v4-pro"));
        assert_eq!(ov.reasoning_effort, Some(Some("low".to_string())));
        assert_eq!(ov.temperature, Some(Some(0.3)));
        assert_eq!(ov.max_tokens, Some(Some(4096)));
    }

    #[tokio::test]
    async fn inspect_runtime_meta_does_not_block_while_turn_locks_are_held() {
        use super::{
            ActiveModelInfo, Arc, HistoryBudget, Message, Mutex, SessionTelemetryState, TaskTable,
        };
        let history_arc = Arc::new(Mutex::new(vec![Message::user("navigate to the door")]));
        let task_state_arc = Arc::new(Mutex::new(TaskTable::default()));
        let telemetry_arc = Arc::new(Mutex::new(SessionTelemetryState::default()));
        {
            let mut st = telemetry_arc.lock().await;
            st.context.window_tokens = Some(100_000);
            st.context.window_source = "catalog".to_string();
            st.context.used_tokens = 40_000;
            st.context.used_pct = Some(40.0);
            st.metrics.tokens_per_sec = Some(52.0);
        }

        // Hold both session turn locks to simulate an in-flight navigation turn.
        let _history_guard = history_arc.lock().await;
        let _tasks_guard = task_state_arc.lock().await;

        let active_model = ActiveModelInfo {
            id: "deepseek-v4".to_string(),
            provider: "deepseek".to_string(),
            model: "deepseek-v4".to_string(),
            reasoning_effort: None,
            temperature: None,
            max_tokens: None,
        };
        let budget = HistoryBudget::new(Some(100_000), "catalog");

        let meta = tokio::time::timeout(
            std::time::Duration::from_millis(200),
            super::build_inspect_runtime_meta(
                &history_arc,
                &task_state_arc,
                &telemetry_arc,
                &budget,
                active_model,
                vec![],
            ),
        )
        .await
        .expect("inspect must return promptly while turn locks are held");

        assert_eq!(meta.model.id, "deepseek-v4");
        assert_eq!(meta.context.used_tokens, 40_000);
        assert_eq!(meta.context.used_pct, Some(40.0));
        assert_eq!(meta.telemetry.tokens_per_sec, Some(52.0));
    }
}
