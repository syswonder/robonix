// SPDX-License-Identifier: MulanPSL-2.0
//! Active RTDL plans: registration, state snapshots, async calls, and cancellation.
//! Builtin query/cancel adapters remain here for the unchanged dispatch module.

use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
use crate::pb::pilot::{CapabilityCall, CapabilityCallResult, Plan, RtdlNode};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use robonix_scribe::warn;
use serde::Deserialize;
use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::Duration;
use tokio::sync::Mutex;

const DEFAULT_CANCEL_WAIT_MS: u64 = 5_000;

/// Shared active-plan state used for progress queries and cancellation.
#[derive(Clone, Default)]
pub struct PlanRuntime {
    /// Active executions keyed by plan ID, shared across RPC handlers and tasks.
    inner: Arc<Mutex<HashMap<String, PlanRun>>>,
    /// Only the hook which requested the stop may finish its corrective calls.
    corrective: Option<(Arc<AtomicBool>, tokio::time::Instant)>,
    /// Wakes waiters when cancellation is requested or a completed plan is removed.
    changed: Arc<tokio::sync::Notify>,
}

/// Identifies an in-flight asynchronous capability call so it can be canceled.
#[derive(Clone)]
pub struct RunningAsyncCall {
    /// Original capability call ID used to track the call within its plan.
    pub call_id: String,
    /// Provider responsible for the asynchronous execution.
    pub provider_id: String,
    /// Contract ID used to request cancellation from the provider.
    pub cancel_contract: String,
    /// Provider-issued execution ID sent to the cancel contract.
    pub run_id: String,
}

/// Mutable progress and cancellation state retained for one active plan.
struct PlanRun {
    /// Whether cancellation has been requested, even if calls are still draining.
    cancelled: bool,
    /// Identifies the rule invocation that stopped the plan until the next cancellation.
    stopped_by: Option<Arc<AtomicBool>>,
    /// Calls still available for cancellation, keyed by capability call ID.
    running_async: HashMap<String, RunningAsyncCall>,
    /// Plan-level description (the root node's description = the overall task),
    /// so `get_all_plans` can tell the LLM what each running plan is.
    description: String,
    /// Static op list snapshotted at register time (arena order), so
    /// `get_plan_status` can report op_ids/descriptions the LLM can target.
    ops: Vec<OpMeta>,
    /// op_id → latest RTDL node state observed during execution. Absent = the
    /// op has not started yet (reported as `pending`).
    op_state: HashMap<String, u32>,
}

/// One op's static identity, snapshotted from the plan arena at register time.
#[derive(Clone)]
struct OpMeta {
    /// Stable node identity used in progress queries and state updates.
    op_id: String,
    /// Human-readable task performed by this node.
    description: String,
    /// RTDL node kind distinguishing sequence, parallel, and capability calls.
    node_kind: u32,
    /// Provider targeted by a capability call; empty for nodes without a call.
    provider_id: String,
    /// Contract targeted by a capability call; empty for nodes without a call.
    contract_id: String,
}

impl From<&RtdlNode> for OpMeta {
    fn from(node: &RtdlNode) -> Self {
        Self {
            op_id: node.op_id.clone(),
            description: node.description.clone(),
            node_kind: node.node_kind,
            provider_id: node
                .call
                .as_ref()
                .map(|call| call.provider_id.clone())
                .unwrap_or_default(),
            contract_id: node
                .call
                .as_ref()
                .map(|call| call.contract_id.clone())
                .unwrap_or_default(),
        }
    }
}

/// Calls claimed under the plan lock for cancellation after releasing it.
struct CancelSnapshot {
    /// Calls removed from the plan's tracking table to receive cancel requests.
    async_calls: Vec<RunningAsyncCall>,
}

/// Plans and calls captured together when canceling all active plans.
struct CancelAllSnapshot {
    /// Calls claimed from active plans for provider cancellation requests.
    async_calls: Vec<RunningAsyncCall>,
    /// Plans whose completion must be checked after cancellation is requested.
    plan_ids: Vec<String>,
}

/// JSON arguments selecting a plan to cancel and how long to await completion.
#[derive(Deserialize)]
struct CancelPlanArgs {
    /// ID of the RTDL plan to cancel.
    plan_id: String,
    /// Optional completion wait in milliseconds; omission uses the default wait.
    wait_ms: Option<u64>,
}

impl PlanRuntime {
    /// Reserve a plan for either execution RPC without replacing an active execution.
    pub async fn register_plan(&self, plan_id: &str) -> Result<(), String> {
        let mut plans = self.inner.lock().await;
        if plans.contains_key(plan_id) {
            return Err(format!("plan {plan_id} is already active"));
        }
        plans.insert(
            plan_id.into(),
            PlanRun {
                cancelled: false,
                stopped_by: None,
                running_async: HashMap::new(),
                description: String::new(),
                ops: Vec::new(),
                op_state: HashMap::new(),
            },
        );
        Ok(())
    }

    /// Append metadata atomically with the cancellation check; the first node is the root.
    pub async fn record_stream_node(&self, plan_id: &str, node: &RtdlNode) -> bool {
        let mut plans = self.inner.lock().await;
        let Some(run) = plans.get_mut(plan_id) else {
            return false;
        };
        if run.cancelled {
            return false;
        }
        if run.ops.is_empty() {
            run.description = node.description.clone();
        }
        run.ops.push(OpMeta::from(node));
        true
    }

    /// Snapshot a plan's op list (arena order) so `get_plan_status` can report
    /// the op_ids/descriptions the LLM may target. Called right after
    /// `register_plan`. No-op if the plan is not in the active table.
    pub async fn record_plan_ops(&self, plan: &Plan) {
        let ops: Vec<OpMeta> = plan.nodes.iter().map(OpMeta::from).collect();
        let description = plan
            .nodes
            .get(plan.root_index as usize)
            .map(|n| n.description.clone())
            .unwrap_or_default();
        if let Some(run) = self.inner.lock().await.get_mut(&plan.plan_id) {
            run.ops = ops;
            run.description = description;
        }
    }

    /// Record the latest observed RTDL state for an op. Called by the execution
    /// loop / async poller alongside every node_state event it streams, so
    /// `get_plan_status` reflects live progress. No-op for unknown plans.
    pub async fn record_op_state(&self, plan_id: &str, op_id: &str, state: u32) {
        if let Some(run) = self.inner.lock().await.get_mut(plan_id) {
            run.op_state.insert(op_id.to_string(), state);
        }
    }

    /// Apply the `get_plan_status` builtin: return the plan's ops as JSON, each
    /// with `op_id`, `kind`, `description`, and current `state`.
    /// Errors when the plan is not in the active table (stale/wrong id, or
    /// already finished) — it is a query,
    /// so "not found" is an error; use `get_all_plans` to check liveness.
    pub async fn get_plan_status_builtin(&self, call: &CapabilityCall) -> CapabilityCallResult {
        /// JSON arguments selecting the active plan whose progress is requested.
        #[derive(Deserialize)]
        struct Args {
            /// ID of the active RTDL plan to inspect.
            plan_id: String,
        }
        let args: Args = match serde_json::from_str(&call.args_json) {
            Ok(a) => a,
            Err(e) => return error_result(call, format!("invalid get_plan_status args: {e}")),
        };
        let plans = self.inner.lock().await;
        let Some(run) = plans.get(&args.plan_id) else {
            // A query for a specific plan that is not in the active table is an
            // error (the id is stale or wrong) — unlike cancel
            // commands, which are idempotent "ensure stopped" no-ops. Use
            // get_all_plans to check whether a plan is still running.
            return error_result(
                call,
                format!(
                    "get_plan_status: no active RTDL plan '{}' (it never existed or already finished/cancelled); call get_all_plans to list running plans",
                    args.plan_id
                ),
            );
        };
        let ops: Vec<serde_json::Value> = run
            .ops
            .iter()
            .map(|op| {
                let state = run
                    .op_state
                    .get(&op.op_id)
                    .map(|s| state_label(*s))
                    .unwrap_or("pending");
                serde_json::json!({
                    "op_id": op.op_id,
                    "kind": kind_label(op.node_kind),
                    "description": op.description,
                    "provider_id": op.provider_id,
                    "contract_id": op.contract_id,
                    "state": state,
                })
            })
            .collect();
        ok_result(
            call,
            serde_json::json!({
                "plan_id": args.plan_id,
                "running": true,
                "cancelled": run.cancelled,
                "ops": ops,
            })
            .to_string(),
        )
    }

    /// Apply the `get_all_plans` builtin: list every active RTDL plan with its
    /// op count and cancelled flag. Lets the LLM discover which plans are
    /// running before inspecting one with `get_plan_status`. Takes no args.
    pub async fn get_all_plans_builtin(&self, call: &CapabilityCall) -> CapabilityCallResult {
        ok_result(call, self.active_plans_json().await)
    }

    /// Return Executor's authoritative active-plan table for control-plane
    /// observers. Reading this snapshot does not register a query plan.
    pub async fn active_plans_json(&self) -> String {
        let plans = self.inner.lock().await;
        let mut entries: Vec<(&String, &PlanRun)> = plans.iter().collect();
        entries.sort_by_key(|(id, _)| id.parse::<u64>().unwrap_or(u64::MAX));
        let list: Vec<serde_json::Value> = entries
            .iter()
            .map(|(id, run)| {
                serde_json::json!({
                    "plan_id": id,
                    "description": run.description,
                    "op_count": run.ops.len(),
                    "cancelled": run.cancelled,
                    "ops": run.ops.iter().map(|op| serde_json::json!({
                        "op_id": op.op_id,
                        "kind": kind_label(op.node_kind),
                        "description": op.description,
                        "provider_id": op.provider_id,
                        "contract_id": op.contract_id,
                        "state": run.op_state.get(&op.op_id)
                            .map(|state| state_label(*state))
                            .unwrap_or("pending"),
                    })).collect::<Vec<_>>(),
                })
            })
            .collect();
        serde_json::json!({ "count": list.len(), "plans": list }).to_string()
    }

    /// Atomically remove a plan, retain cancellation racing with completion, and notify waiters.
    pub async fn complete_plan(&self, plan_id: &str) -> bool {
        let cancelled = self
            .inner
            .lock()
            .await
            .remove(plan_id)
            .is_some_and(|run| run.cancelled);
        self.changed.notify_waiters();
        cancelled
    }

    pub(crate) fn for_corrective_calls(&self, owner: &Arc<AtomicBool>) -> Self {
        Self {
            corrective: Some((
                owner.clone(),
                tokio::time::Instant::now() + Duration::from_secs(5),
            )),
            ..self.clone()
        }
    }

    fn cancelled_for_call(&self, run: &PlanRun) -> bool {
        run.cancelled
            && !self.corrective.as_ref().is_some_and(|(owner, deadline)| {
                tokio::time::Instant::now() < *deadline
                    && run
                        .stopped_by
                        .as_ref()
                        .is_some_and(|stopped_by| Arc::ptr_eq(stopped_by, owner))
            })
    }

    pub(crate) fn corrective_deadline(&self) -> Option<tokio::time::Instant> {
        self.corrective.as_ref().map(|(_, deadline)| *deadline)
    }

    /// Return whether cancellation applies to this caller.
    pub async fn is_cancelled(&self, plan_id: &str) -> bool {
        self.inner
            .lock()
            .await
            .get(plan_id)
            .is_some_and(|run| self.cancelled_for_call(run))
    }

    /// Wait for cancellation without losing a notification between registration and checking.
    pub async fn wait_cancelled(&self, plan_id: &str) {
        loop {
            let changed = self.changed.notified();
            tokio::pin!(changed);
            changed.as_mut().enable();
            if self.is_cancelled(plan_id).await {
                return;
            }
            if let Some(deadline) = self.corrective_deadline() {
                if tokio::time::timeout_at(deadline, changed).await.is_err() {
                    return;
                }
            } else {
                changed.await;
            }
        }
    }

    /// Add one async capability call to the plan's cancellation set, or cancel
    /// it immediately if the plan has already been marked cancelled.
    ///
    /// Returns `true` when the call was registered for normal polling. Returns
    /// `false` when the runtime sent the provider cancel contract instead.
    pub async fn register_or_cancel_async_call(
        &self,
        plan_id: &str,
        call: RunningAsyncCall,
        self_provider_id: &str,
        atlas: &mut AtlasClient,
    ) -> bool {
        let cancelled_call = {
            let mut plans = self.inner.lock().await;
            let Some(run) = plans.get_mut(plan_id) else {
                return true;
            };
            if self.cancelled_for_call(run) {
                Some(call)
            } else {
                run.running_async.insert(call.call_id.clone(), call);
                None
            }
        };

        if let Some(call) = cancelled_call {
            let _ = cancel_async_call(self_provider_id, &call, atlas).await;
            false
        } else {
            true
        }
    }

    /// Remove an async call once it reaches a terminal state.
    pub async fn unregister_async_call(&self, plan_id: &str, call_id: &str) {
        if let Some(run) = self.inner.lock().await.get_mut(plan_id) {
            run.running_async.remove(call_id);
        }
    }

    /// If a cancelled plan still owns `call_id`, remove it and send its cancel
    /// contract. Calls already claimed by `cancel_plan` become a no-op here.
    pub async fn cancel_async_call_for_plan(
        &self,
        plan_id: &str,
        call_id: &str,
        self_provider_id: &str,
        atlas: &mut AtlasClient,
    ) {
        let running = {
            let mut plans = self.inner.lock().await;
            plans.get_mut(plan_id).and_then(|run| {
                if self.cancelled_for_call(run) {
                    run.running_async.remove(call_id)
                } else {
                    None
                }
            })
        };
        // If running_async contains this call, cancel it.
        if let Some(running) = running {
            let _ = cancel_async_call(self_provider_id, &running, atlas).await;
        }
    }

    /// Apply the `cancel_plan` builtin.
    ///
    /// Cancellation is best-effort: future sequence children are skipped by the
    /// executor loop, and currently running async capability calls receive their
    /// required `<contract_id>/cancel` call. Synchronous calls already in
    /// progress are allowed to return naturally.
    pub async fn cancel_plan_builtin(
        &self,
        call: &CapabilityCall,
        self_provider_id: &str,
        atlas: &mut AtlasClient,
    ) -> CapabilityCallResult {
        let args: CancelPlanArgs = match serde_json::from_str(&call.args_json) {
            Ok(args) => args,
            Err(e) => return error_result(call, format!("invalid cancel_plan args: {e}")),
        };
        let (_, output) = self
            .cancel_plan_control(
                &args.plan_id,
                args.wait_ms.unwrap_or(DEFAULT_CANCEL_WAIT_MS),
                self_provider_id,
                atlas,
            )
            .await;
        CapabilityCallResult {
            call_id: call.call_id.clone(),
            provider_id: call.provider_id.clone(),
            contract_id: call.contract_id.clone(),
            success: true,
            output,
            error: String::new(),
        }
    }

    /// Out-of-band target cancellation used by Pilot meta ops and the legacy
    /// builtin wrapper. Returns whether the plan reached terminal state before
    /// the deadline plus a stable, idempotent message.
    pub async fn cancel_plan_control(
        &self,
        plan_id: &str,
        wait_ms: u64,
        self_provider_id: &str,
        atlas: &mut AtlasClient,
    ) -> (bool, String) {
        let snapshot = match self.begin_cancel(plan_id).await {
            Ok(snapshot) => snapshot,
            Err(_) => {
                return (
                    true,
                    format!(
                        "RTDL plan '{plan_id}' is not running (already finished or cancelled); nothing to cancel."
                    ),
                );
            }
        };
        self.finish_cancel(plan_id, wait_ms, self_provider_id, atlas, snapshot)
            .await
    }

    pub(crate) async fn stop_for_sentinel(
        &self,
        plan_id: &str,
        owner: &Arc<AtomicBool>,
        provider_id: &str,
        atlas: &mut AtlasClient,
    ) {
        if let Ok(snapshot) = self.begin_cancel_from(plan_id, Some(owner)).await {
            self.finish_cancel(plan_id, 0, provider_id, atlas, snapshot)
                .await;
        }
    }

    async fn finish_cancel(
        &self,
        plan_id: &str,
        wait_ms: u64,
        self_provider_id: &str,
        atlas: &mut AtlasClient,
        snapshot: CancelSnapshot,
    ) -> (bool, String) {
        let mut cancel_errors = Vec::new();
        for running in &snapshot.async_calls {
            if let Err(error) = cancel_async_call(self_provider_id, running, atlas).await {
                warn!(
                    "[executor] cancel_plan async cancel failed for {}: {error:#}",
                    running.call_id
                );
                cancel_errors.push(format!("{}: {error:#}", running.call_id));
            }
        }
        let completed = self.wait_until_inactive(plan_id, wait_ms).await;
        let mut message = format!(
            "Cancellation was requested for RTDL plan '{plan_id}'; cancelled=true, completed={completed}, async_cancel_attempts={}.",
            snapshot.async_calls.len()
        );
        if !cancel_errors.is_empty() {
            message.push_str(" Some async cancel requests failed: ");
            message.push_str(&cancel_errors.join("; "));
        }
        (completed, message)
    }

    /// Cancel every active plan and make best-effort cancel calls for running async work.
    pub async fn cancel_all_plans(&self, self_provider_id: &str, atlas: &mut AtlasClient) -> bool {
        let (_, completed) = self
            .cancel_all_plans_except(self_provider_id, atlas, None, DEFAULT_CANCEL_WAIT_MS)
            .await;
        completed
    }

    /// Cancel every active plan except an optional control plan and wait for
    /// the targets to leave the active table.
    pub async fn cancel_all_plans_except(
        &self,
        self_provider_id: &str,
        atlas: &mut AtlasClient,
        except_plan_id: Option<&str>,
        wait_ms: u64,
    ) -> (usize, bool) {
        let snapshot = self.begin_cancel_all(except_plan_id).await;
        let target_count = snapshot.plan_ids.len();
        for running in &snapshot.async_calls {
            if let Err(e) = cancel_async_call(self_provider_id, running, atlas).await {
                warn!(
                    "[executor] cancel_all_plans async cancel failed for {}: {e:#}",
                    running.call_id
                );
            }
        }
        let completed = self
            .wait_until_all_inactive(&snapshot.plan_ids, wait_ms)
            .await;
        (target_count, completed)
    }

    /// Mark a plan cancelled and return the state needed by `cancel_plan`.
    ///
    /// This pure runtime step is separated from atlas/MCP cancel calls so tests
    /// can cover unknown-plan and cancellation-state behavior without a live
    /// atlas server.
    async fn begin_cancel(&self, plan_id: &str) -> Result<CancelSnapshot, String> {
        self.begin_cancel_from(plan_id, None).await
    }

    async fn begin_cancel_from(
        &self,
        plan_id: &str,
        owner: Option<&Arc<AtomicBool>>,
    ) -> Result<CancelSnapshot, String> {
        let mut plans = self.inner.lock().await;
        let Some(run) = plans.get_mut(plan_id) else {
            return Err(format!("unknown plan_id '{plan_id}'"));
        };
        run.stopped_by = if run.cancelled { None } else { owner.cloned() };
        run.cancelled = true;
        self.changed.notify_waiters();
        Ok(CancelSnapshot {
            async_calls: run
                .running_async
                .drain()
                .map(|(_, running)| running)
                .collect(),
        })
    }

    /// Mark every active plan cancelled and drain their async cancel sets into
    /// one snapshot. Provider cancel calls happen after the runtime lock is
    /// released by `cancel_all_plans`.
    async fn begin_cancel_all(&self, except_plan_id: Option<&str>) -> CancelAllSnapshot {
        let mut plans = self.inner.lock().await;
        let mut async_calls = Vec::new();
        let mut plan_ids = Vec::new();
        for (plan_id, run) in plans.iter_mut() {
            if except_plan_id == Some(plan_id.as_str()) {
                continue;
            }
            run.cancelled = true;
            run.stopped_by = None;
            plan_ids.push(plan_id.clone());
            async_calls.extend(run.running_async.drain().map(|(_, running)| running));
        }
        self.changed.notify_waiters();
        CancelAllSnapshot {
            async_calls,
            plan_ids,
        }
    }

    async fn wait_until_inactive(&self, plan_id: &str, wait_ms: u64) -> bool {
        self.wait_until_all_inactive(&[plan_id.to_string()], wait_ms)
            .await
    }

    /// Register notification before reading durable state to avoid lost wakeups.
    async fn wait_until_all_inactive(&self, plan_ids: &[String], wait_ms: u64) -> bool {
        let wait = async {
            loop {
                let notified = self.changed.notified();
                tokio::pin!(notified);
                notified.as_mut().enable();
                let all_inactive = {
                    let plans = self.inner.lock().await;
                    plan_ids.iter().all(|plan_id| !plans.contains_key(plan_id))
                };
                if all_inactive {
                    return;
                }
                notified.await;
            }
        };
        tokio::time::timeout(Duration::from_millis(wait_ms), wait)
            .await
            .is_ok()
    }
}

/// Call a provider's async cancel contract through atlas/MCP.
///
/// The cancel payload mirrors the status polling payload and sends `run_id`
/// when present. Atlas channels are disconnected after the MCP request returns.
async fn cancel_async_call(
    consumer_id: &str,
    running: &RunningAsyncCall,
    atlas: &mut AtlasClient,
) -> anyhow::Result<()> {
    let args = if running.run_id.is_empty() {
        "{}".to_string()
    } else {
        serde_json::json!({ "run_id": running.run_id }).to_string()
    };
    let cancel_call = CapabilityCall {
        call_id: format!("cancel-{}", uuid::Uuid::new_v4()),
        provider_id: running.provider_id.clone(),
        contract_id: running.cancel_contract.clone(),
        args_json: args,
    };
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    let (channel_id, endpoint, _) = crate::dispatch::with_deadline(
        Some(deadline),
        atlas.connect_capability(
            consumer_id,
            &running.provider_id,
            &running.cancel_contract,
            atlas_pb::Transport::Mcp,
        ),
    )
    .await?;
    let result = tokio::time::timeout_at(
        deadline,
        crate::dispatch::mcp::execute(&cancel_call, &endpoint),
    )
    .await;
    crate::dispatch::release_channel(atlas, &channel_id).await;
    let result = result?;
    if result.success {
        Ok(())
    } else {
        anyhow::bail!("{}", result.error)
    }
}

/// Build a failed capability result for a builtin.
fn error_result(call: &CapabilityCall, error: String) -> CapabilityCallResult {
    CapabilityCallResult {
        call_id: call.call_id.clone(),
        provider_id: call.provider_id.clone(),
        contract_id: call.contract_id.clone(),
        success: false,
        output: String::new(),
        error,
    }
}

/// Human-readable label for an RTDL node state (for `get_plan_status` JSON).
fn state_label(state: u32) -> &'static str {
    match RtdlNodeStateEnum::try_from(state as i32) {
        Ok(RtdlNodeStateEnum::Pending) => "pending",
        Ok(RtdlNodeStateEnum::Running) => "running",
        Ok(RtdlNodeStateEnum::Succeeded) => "succeeded",
        Ok(RtdlNodeStateEnum::Failed) => "failed",
        Ok(RtdlNodeStateEnum::Canceled) => "canceled",
        Ok(RtdlNodeStateEnum::Timeout) => "timeout",
        Ok(RtdlNodeStateEnum::Paused) => "paused",
        Ok(RtdlNodeStateEnum::Verifying) => "verifying",
        _ => "unknown",
    }
}

/// Label an RTDL node kind (0=sequence, 1=parallel, 2=do).
fn kind_label(node_kind: u32) -> &'static str {
    match node_kind {
        0 => "sequence",
        1 => "parallel",
        2 => "do",
        _ => "unknown",
    }
}

/// Build a successful capability result for a builtin.
fn ok_result(call: &CapabilityCall, output: String) -> CapabilityCallResult {
    CapabilityCallResult {
        call_id: call.call_id.clone(),
        provider_id: call.provider_id.clone(),
        contract_id: call.contract_id.clone(),
        success: true,
        output,
        error: String::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn begin_cancel_unknown_plan_fails() {
        let runtime = PlanRuntime::default();
        let err = match runtime.begin_cancel("missing").await {
            Ok(_) => panic!("missing plan should not cancel"),
            Err(err) => err,
        };
        assert!(err.contains("unknown plan_id"));
    }

    #[tokio::test]
    async fn registered_plan_starts_uncancelled_then_flips() {
        let runtime = PlanRuntime::default();
        runtime.register_plan("p").await.unwrap();
        assert!(!runtime.is_cancelled("p").await);
        let cancelled = runtime.wait_cancelled("p");
        tokio::pin!(cancelled);
        tokio::select! {
            _ = &mut cancelled => panic!("uncancelled plan woke cancellation waiter"),
            _ = tokio::task::yield_now() => {},
        }
        runtime.begin_cancel("p").await.unwrap();
        tokio::time::timeout(Duration::from_secs(1), &mut cancelled)
            .await
            .unwrap();
        assert!(runtime.is_cancelled("p").await);
    }

    #[tokio::test]
    async fn only_the_stopping_hook_can_finish_before_external_cancellation() {
        let runtime = PlanRuntime::default();
        runtime.register_plan("p").await.unwrap();
        let owner = Arc::new(AtomicBool::new(true));
        let corrective = runtime.for_corrective_calls(&owner);
        let other = runtime.for_corrective_calls(&Arc::new(AtomicBool::new(true)));
        runtime.begin_cancel_from("p", Some(&owner)).await.unwrap();
        assert!(runtime.is_cancelled("p").await);
        assert!(other.is_cancelled("p").await);
        assert!(!corrective.is_cancelled("p").await);
        runtime.begin_cancel("p").await.unwrap();
        assert!(corrective.is_cancelled("p").await);
    }

    #[tokio::test]
    async fn begin_cancel_drains_async_calls() {
        let runtime = PlanRuntime::default();
        runtime.register_plan("p").await.unwrap();
        {
            let mut plans = runtime.inner.lock().await;
            plans
                .get_mut("p")
                .unwrap()
                .running_async
                .insert("c".into(), running_call("c"));
        }

        let snapshot = runtime.begin_cancel("p").await.unwrap();

        assert_eq!(snapshot.async_calls.len(), 1);
        let plans = runtime.inner.lock().await;
        assert!(plans.get("p").unwrap().running_async.is_empty());
    }

    #[tokio::test]
    async fn begin_cancel_all_marks_every_plan() {
        let runtime = PlanRuntime::default();
        runtime.register_plan("p1").await.unwrap();
        runtime.register_plan("p2").await.unwrap();
        let snapshot = runtime.begin_cancel_all(None).await;

        assert!(snapshot.async_calls.is_empty());
        assert!(runtime.is_cancelled("p1").await);
        assert!(runtime.is_cancelled("p2").await);
    }

    #[tokio::test]
    async fn begin_cancel_all_excludes_control_plan() {
        let runtime = PlanRuntime::default();
        runtime.register_plan("task").await.unwrap();
        runtime.register_plan("control").await.unwrap();

        let snapshot = runtime.begin_cancel_all(Some("control")).await;

        assert_eq!(snapshot.plan_ids, vec!["task"]);
        assert!(runtime.is_cancelled("task").await);
        assert!(!runtime.is_cancelled("control").await);
    }

    fn running_call(call_id: &str) -> RunningAsyncCall {
        RunningAsyncCall {
            call_id: call_id.into(),
            provider_id: "provider".into(),
            cancel_contract: "robonix/test/cancel".into(),
            run_id: "r".into(),
        }
    }

    fn status_call(args_json: &str) -> CapabilityCall {
        CapabilityCall {
            call_id: "c".into(),
            provider_id: "executor".into(),
            contract_id: "robonix/system/executor/builtin/get_plan_status".into(),
            args_json: args_json.into(),
        }
    }

    /// Status queries retain node identity and progress after cancellation controls are simplified.
    #[tokio::test]
    async fn get_plan_status_reports_ops_states() {
        use crate::pb::pilot::{Plan, RtdlNode};
        let runtime = PlanRuntime::default();
        runtime.register_plan("p").await.unwrap();
        let plan = Plan {
            plan_id: "p".into(),
            session_id: "s".into(),
            round: 0,
            root_index: 0,
            nodes: vec![
                RtdlNode {
                    node_kind: 0,
                    children: vec![1],
                    call: None,
                    op_id: "1".into(),
                    description: "sequence".into(),
                },
                RtdlNode {
                    node_kind: 2,
                    children: vec![],
                    call: Some(CapabilityCall {
                        call_id: "camera-1".into(),
                        provider_id: "realsense_camera".into(),
                        contract_id: "robonix/primitive/camera/capture".into(),
                        args_json: "{}".into(),
                    }),
                    op_id: "2".into(),
                    description: "take snapshot".into(),
                },
            ],
            auth_session_token: String::new(),
        };
        runtime.record_plan_ops(&plan).await;
        runtime
            .record_op_state("p", "2", RtdlNodeStateEnum::Running as u32)
            .await;
        let r = runtime
            .get_plan_status_builtin(&status_call(r#"{"plan_id":"p"}"#))
            .await;
        assert!(r.success, "{}", r.error);
        // op 2 is running; op 1 has not started (pending).
        assert!(r.output.contains(r#""op_id":"2""#));
        assert!(r.output.contains(r#""state":"running""#));
        assert!(r.output.contains(r#""state":"pending""#));
        assert!(r.output.contains(r#""running":true"#));
        assert!(r.output.contains("realsense_camera"));
        assert!(r.output.contains("robonix/primitive/camera/capture"));
    }

    #[tokio::test]
    async fn get_all_plans_lists_active_plans() {
        let runtime = PlanRuntime::default();
        let empty = runtime.get_all_plans_builtin(&status_call("{}")).await;
        assert!(empty.success);
        assert!(empty.output.contains(r#""count":0"#));

        use crate::pb::pilot::{Plan, RtdlNode};
        runtime.register_plan("p1").await.unwrap();
        runtime
            .record_plan_ops(&Plan {
                plan_id: "p1".into(),
                session_id: "s".into(),
                round: 0,
                root_index: 0,
                nodes: vec![RtdlNode {
                    node_kind: 0,
                    children: vec![],
                    call: None,
                    op_id: "1".into(),
                    description: "drive to the kitchen".into(),
                }],
                auth_session_token: String::new(),
            })
            .await;
        runtime.register_plan("p2").await.unwrap();
        let r = runtime.get_all_plans_builtin(&status_call("{}")).await;
        assert!(r.success);
        assert!(r.output.contains(r#""count":2"#));
        assert!(r.output.contains(r#""plan_id":"p1""#));
        assert!(r.output.contains(r#""plan_id":"p2""#));
        // p1's plan-level description (root node) is surfaced for the LLM.
        assert!(r.output.contains(r#""description":"drive to the kitchen""#));
        let snapshot = runtime.active_plans_json().await;
        assert!(snapshot.contains(r#""plan_id":"p1""#));
        assert!(snapshot.contains(r#""ops""#));
    }

    #[tokio::test]
    async fn get_plan_status_unknown_plan_errors() {
        let runtime = PlanRuntime::default();
        let r = runtime
            .get_plan_status_builtin(&status_call(r#"{"plan_id":"missing"}"#))
            .await;
        assert!(!r.success);
        assert!(r.error.contains("no active RTDL plan"));
    }
}
