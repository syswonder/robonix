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
    Failure, GetModuleHealthRequest, GetModuleHealthResponse, ModuleHealth, ModuleHealthReport,
    failure::FailureEnum as Category,
};
use crate::pb::pilot::{
    BatchResult, PilotEvent, Plan, RtdlNodeState, SessionStatusEvent, Task, TaskStateEvent,
};
use crate::planner::{self, ExecutorConn, HistoryBudget, SessionForest};
use crate::tasks::TaskTable;
use crate::transcript::Transcript;
use crate::vlm::{Message, VlmClient};
use anyhow::Context;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::ChannelContract;
use robonix_atlas::client::channel::grpc::{failure_status, status_failure};
use robonix_atlas::pb::Transport;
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
/// A caller is complete after FinalText or a failed turn, while the underlying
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
                Ok(item) => {
                    // A newer same-session SubmitTask owns all subsequent
                    // user-facing events. Closing this stale view prevents one
                    // supervisor reply from being rendered by every historical
                    // request stream while leaving its RTDL trees untouched.
                    if reply_generation.load(Ordering::Acquire) != generation {
                        break;
                    }
                    let complete = match &item {
                        Ok(event) => {
                            event.event_kind == EVT_FINAL_TEXT
                                || event
                                    .status
                                    .as_ref()
                                    .is_some_and(|s| s.state == SessionState::Failed as u32)
                        }
                        Err(_) => true,
                    };
                    if tx.send(item).await.is_err() || complete {
                        break;
                    }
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

fn failed_turn(session_id: &str, error: &anyhow::Error, fallback: Category) -> PilotEvent {
    let failure = error
        .downcast_ref::<Failure>()
        .map(|failure| {
            let mut failure = failure.clone();
            for context in error.chain().rev().skip(1) {
                failure.detail.insert_str(0, &format!("{context}: "));
            }
            failure
        })
        .or_else(|| {
            error
                .downcast_ref::<Status>()
                .and_then(status_failure::<Failure>)
                .filter(|f| !f.component.is_empty() && !f.summary.is_empty())
        })
        .unwrap_or_else(|| {
            let (component, summary, hint) = match fallback {
                Category::NotAvailable => (
                    "executor",
                    "Pilot could not reach Executor.",
                    "Check Executor's registration with Atlas.",
                ),
                _ => (
                    "pilot",
                    "Pilot could not finish this turn.",
                    "Check the Pilot log and retry the task.",
                ),
            };
            Failure {
                component: component.into(),
                category: fallback as u32,
                summary: summary.into(),
                hint: hint.into(),
                detail: format!("{error:#}"),
                ..Default::default()
            }
        });
    pack(
        session_id,
        PilotStreamBody::Status(SessionStatusEvent {
            session_id: session_id.into(),
            state: SessionState::Failed as u32,
            message: format!("{} {}", failure.summary, failure.hint),
            failure: Some(failure),
        }),
    )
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
    vlm: VlmClient,
    history_budget: HistoryBudget,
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
    pub fn new(
        atlas: AtlasClient,
        provider_id: String,
        require_keystone: bool,
        vlm: VlmClient,
        history_budget: HistoryBudget,
    ) -> Self {
        Self {
            atlas,
            provider_id,
            require_keystone,
            vlm,
            history_budget,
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
        .map_err(|error| {
            error
                .downcast::<Status>()
                .unwrap_or_else(|error| Status::unavailable(format!("resolve Keystone: {error:#}")))
        })?;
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
                        failure: None,
                    }),
                )))
                .await;
            return Ok(Response::new(ReceiverStream::new(rx)));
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
                    let failure = Failure {
                        component: "pilot".into(),
                        category: Category::Precondition as u32,
                        summary: "The requested turn is no longer active.".into(),
                        hint: "Send the message to the current turn.".into(),
                        detail: format!(
                            "Expected turn {expected}, active turn {}",
                            existing.turn_id
                        ),
                        ..Default::default()
                    };
                    return Err(failure_status(
                        tonic::Code::FailedPrecondition,
                        &failure.summary,
                        &failure,
                    ));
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
        let vlm = self.vlm.clone();
        let history_budget = self.history_budget.clone();
        let session_id = task.session_id.clone();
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
                        failure: None,
                    }),
                )))
                .await;

            let mut atlas_for_turn = atlas.clone();
            let mut executor =
                match build_executor_conn(atlas, &provider_id, &task.auth_session_token).await {
                    Ok(e) => e,
                    Err(e) => {
                        let _ = tx
                            .send(Ok(failed_turn(&session_id, &e, Category::NotAvailable)))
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
            let result = planner::run_turn(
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
                let _ = tx
                    .send(Ok(failed_turn(&session_id, &e, Category::Internal)))
                    .await;
            }

            term_signals.lock().await.remove(&session_id);
            steers.lock().await.remove(&session_id);
        });

        Ok(Response::new(rx))
    }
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
        subscribe_turn_events, task_is_abort_turn, task_is_steer,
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
    async fn relay_preserves_transport_status_details() {
        let (events, _) = tokio::sync::broadcast::channel(8);
        let mut stream = subscribe_turn_events(&events, &Default::default());
        let status =
            tonic::Status::with_details(tonic::Code::Unavailable, "offline", vec![1, 2].into());
        events.send(Err(status)).unwrap();
        let error = stream.next().await.unwrap().unwrap_err();
        assert_eq!(error.code(), tonic::Code::Unavailable);
        assert_eq!(error.message(), "offline");
        assert_eq!(error.details(), &[1, 2]);
        assert!(stream.next().await.is_none());
    }

    #[tokio::test]
    async fn failure_ends_only_the_current_subscription_and_keeps_the_cause() {
        let (events, _) = tokio::sync::broadcast::channel(8);
        let generation = Default::default();
        let mut stale = subscribe_turn_events(&events, &generation);
        let mut current = subscribe_turn_events(&events, &generation);
        let failure = super::Failure {
            component: "pilot/vlm".into(),
            category: super::Category::Timeout as u32,
            summary: "Model timed out.".into(),
            hint: "Check the server.".into(),
            detail: "No response after 30s".into(),
            ..Default::default()
        };
        let error = anyhow::Error::new(failure.clone()).context("open stream");
        let event = super::failed_turn("s", &error, super::Category::Internal);
        events.send(Ok(event)).unwrap();
        assert!(stale.next().await.is_none());
        let event = current.next().await.unwrap().unwrap();
        let status = event.status.unwrap();
        assert_eq!(status.state, super::SessionState::Failed as u32);
        assert_eq!(status.message, "Model timed out. Check the server.");
        assert_eq!(
            status.failure.unwrap().detail,
            "open stream: No response after 30s"
        );
        assert!(current.next().await.is_none());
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
}
