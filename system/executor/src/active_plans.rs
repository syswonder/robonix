// SPDX-License-Identifier: MulanPSL-2.0
//! Active RTDL plans: registration, state snapshots, async calls, and cancellation.

use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
use crate::pb::pilot::{CapabilityCall, CapabilityCallResult, Plan, RtdlNode};
use crate::sentinel_runtime::SentinelIdentity;
use robonix_atlas::client::channel::Channel;
use robonix_scribe::warn;
use serde::Deserialize;
use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::Duration;
use tokio::sync::Mutex;

pub(crate) const DEFAULT_CANCEL_WAIT_MS: u64 = 5_000;

/// Shared active-plan state used for progress queries and cancellation.
#[derive(Clone, Default)]
pub struct PlanRuntime {
    /// Active executions keyed by plan ID, shared across RPC handlers and tasks.
    inner: Arc<Mutex<HashMap<String, PlanRun>>>,
    /// Only the hook which requested the stop may finish its corrective calls.
    corrective: Option<(Arc<AtomicBool>, tokio::time::Instant)>,
    /// Lifecycle admission flag, updated under the plan lock and observed by idle RPCs.
    admission_closed: tokio::sync::watch::Sender<bool>,
    /// Wakes waiters when cancellation is requested or a completed plan is removed.
    changed: Arc<tokio::sync::Notify>,
}

/// Identifies an in-flight asynchronous capability call so it can be canceled.
#[derive(Clone)]
pub struct RunningAsyncCall {
    /// Original capability call ID used to track the call within its plan.
    pub call_id: String,
    /// Execution handle retained by the Atlas client until confirmed termination.
    pub channel: Channel,
}

/// Mutable progress and cancellation state retained for one active plan.
struct PlanRun {
    /// Keystone identity that submitted the plan, used to authorize its controls.
    owner: SentinelIdentity,
    /// Variables bound during execution.
    context: crate::execution_context::ExecutionContext,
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
    /// Close admission atomically with proving that all plan work has drained.
    pub async fn close_admission(&self) -> Result<(), String> {
        let plans = self.inner.lock().await;
        if !plans.is_empty() {
            return Err(
                "Executor has active plans; use ControlPlan to cancel and wait, then retry".into(),
            );
        }
        self.admission_closed.send_replace(true);
        Ok(())
    }

    pub async fn open_admission(&self) {
        let _plans = self.inner.lock().await;
        self.admission_closed.send_replace(false);
    }

    pub fn subscribe_admission(&self) -> tokio::sync::watch::Receiver<bool> {
        self.admission_closed.subscribe()
    }

    pub fn is_accepting_plans(&self) -> bool {
        !*self.admission_closed.borrow()
    }

    /// Reserve a plan for either execution RPC without replacing an active execution.
    pub async fn register_plan(
        &self,
        plan_id: &str,
        owner: SentinelIdentity,
    ) -> Result<(), String> {
        let mut plans = self.inner.lock().await;
        if !self.is_accepting_plans() {
            return Err("Executor is not accepting plans; activate it before executing".into());
        }
        if plans.contains_key(plan_id) {
            return Err(format!("plan {plan_id} is already active"));
        }
        plans.insert(
            plan_id.into(),
            PlanRun {
                owner,
                context: Default::default(),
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

    pub async fn context(&self, plan_id: &str) -> crate::execution_context::ExecutionContext {
        self.inner
            .lock()
            .await
            .get(plan_id)
            .expect("registered plan")
            .context
            .clone()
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
            if let Err(error) = call.channel.close().await {
                warn!("[executor] cancellation remains unconfirmed: {error:#}");
            }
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

    /// Apply the `cancel_plan` builtin.
    ///
    /// Cancellation is best-effort: future sequence children are skipped by the
    /// executor loop, and currently running async capability calls receive their
    /// required `<contract_id>/cancel` call. Synchronous calls already in
    /// progress are allowed to return naturally.
    pub async fn cancel_plan_builtin(
        &self,
        call: &CapabilityCall,
        caller_plan_id: &str,
    ) -> CapabilityCallResult {
        let args: CancelPlanArgs = match serde_json::from_str(&call.args_json) {
            Ok(args) => args,
            Err(e) => return error_result(call, format!("invalid cancel_plan args: {e}")),
        };
        let Some(caller) = self
            .inner
            .lock()
            .await
            .get(caller_plan_id)
            .map(|run| run.owner.clone())
        else {
            return error_result(call, "calling plan is no longer active".into());
        };
        match self
            .cancel_plan_control(
                &caller,
                &args.plan_id,
                args.wait_ms.unwrap_or(DEFAULT_CANCEL_WAIT_MS),
            )
            .await
        {
            Ok((_, output)) => ok_result(call, output),
            Err(status) => error_result(call, status.message().to_owned()),
        }
    }

    /// Out-of-band target cancellation used by Pilot meta ops and the legacy
    /// builtin wrapper. Returns whether the plan reached terminal state before
    /// the deadline plus a stable, idempotent message.
    pub async fn cancel_plan_control(
        &self,
        caller: &SentinelIdentity,
        plan_id: &str,
        wait_ms: u64,
    ) -> Result<(bool, String), tonic::Status> {
        let Some(snapshot) = self.begin_cancel(Some(caller), None, plan_id).await? else {
            return Ok((
                true,
                format!(
                    "RTDL plan '{plan_id}' is not running (already finished or cancelled); nothing to cancel."
                ),
            ));
        };
        Ok(self.finish_cancel(plan_id, wait_ms, snapshot).await)
    }

    pub(crate) async fn stop_for_sentinel(&self, plan_id: &str, owner: &Arc<AtomicBool>) {
        if let Ok(Some(snapshot)) = self.begin_cancel(None, Some(owner), plan_id).await {
            self.finish_cancel(plan_id, 0, snapshot).await;
        }
    }

    async fn finish_cancel(
        &self,
        plan_id: &str,
        wait_ms: u64,
        snapshot: CancelSnapshot,
    ) -> (bool, String) {
        let mut cancel_errors = Vec::new();
        for running in &snapshot.async_calls {
            if let Err(error) = running.channel.close().await {
                warn!(
                    "[executor] cancel_plan async cancel failed for {}: {error:#}",
                    running.call_id
                );
                cancel_errors.push(format!("{}: {error:#}", running.call_id));
            }
        }
        let completed = self.wait_until_inactive(plan_id, wait_ms).await
            && snapshot
                .async_calls
                .iter()
                .all(|call| call.channel.is_closed());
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

    /// Cancel all active plans and wait for their local completion.
    pub async fn cancel_all_plans(
        &self,
        caller: &SentinelIdentity,
        wait_ms: u64,
    ) -> Result<(usize, bool), tonic::Status> {
        let snapshot = self.begin_cancel_all(caller).await?;
        let target_count = snapshot.plan_ids.len();
        let mut confirmed = true;
        for running in &snapshot.async_calls {
            if let Err(e) = running.channel.close().await {
                confirmed = false;
                warn!(
                    "[executor] cancel_all_plans async cancel failed for {}: {e:#}",
                    running.call_id
                );
            }
        }
        let completed = self
            .wait_until_all_inactive(&snapshot.plan_ids, wait_ms)
            .await;
        Ok((
            target_count,
            completed
                && confirmed
                && snapshot
                    .async_calls
                    .iter()
                    .all(|call| call.channel.is_closed()),
        ))
    }

    /// Mark a plan cancelled and return the state needed by `cancel_plan`.
    ///
    /// This pure runtime step is separated from atlas/MCP cancel calls so tests
    /// can cover unknown-plan and cancellation-state behavior without a live
    /// atlas server.
    async fn begin_cancel(
        &self,
        caller: Option<&SentinelIdentity>,
        owner: Option<&Arc<AtomicBool>>,
        plan_id: &str,
    ) -> Result<Option<CancelSnapshot>, tonic::Status> {
        let mut plans = self.inner.lock().await;
        let Some(run) = plans.get_mut(plan_id) else {
            return Ok(None);
        };
        if caller.is_some_and(|caller| !caller.is_admin() && caller.user_id != run.owner.user_id) {
            return Err(tonic::Status::permission_denied(
                "only the plan owner or an administrator may cancel it",
            ));
        }
        run.stopped_by = if run.cancelled { None } else { owner.cloned() };
        run.cancelled = true;
        self.changed.notify_waiters();
        Ok(Some(CancelSnapshot {
            async_calls: run
                .running_async
                .drain()
                .map(|(_, running)| running)
                .collect(),
        }))
    }

    /// Mark every active plan cancelled and drain their async cancel sets into
    /// one snapshot. Provider cancel calls happen after the runtime lock is
    /// released by `cancel_all_plans`.
    async fn begin_cancel_all(
        &self,
        caller: &SentinelIdentity,
    ) -> Result<CancelAllSnapshot, tonic::Status> {
        let mut plans = self.inner.lock().await;
        if !caller.is_admin() && (caller.known || plans.values().any(|run| run.owner.known)) {
            return Err(tonic::Status::permission_denied(
                "administrator role is required to cancel all authenticated plans",
            ));
        }
        let mut async_calls = Vec::new();
        let mut plan_ids = Vec::new();
        for (plan_id, run) in plans.iter_mut() {
            run.cancelled = true;
            run.stopped_by = None;
            plan_ids.push(plan_id.clone());
            async_calls.extend(run.running_async.drain().map(|(_, running)| running));
        }
        self.changed.notify_waiters();
        Ok(CancelAllSnapshot {
            async_calls,
            plan_ids,
        })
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
        3 => "if",
        4 => "repeat",
        5 => "while",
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
    async fn registered_plan_starts_uncancelled_then_flips() {
        let runtime = PlanRuntime::default();
        runtime
            .register_plan("p", Default::default())
            .await
            .unwrap();
        assert!(!runtime.is_cancelled("p").await);
        let cancelled = runtime.wait_cancelled("p");
        tokio::pin!(cancelled);
        tokio::select! {
            _ = &mut cancelled => panic!("uncancelled plan woke cancellation waiter"),
            _ = tokio::task::yield_now() => {},
        }
        runtime
            .begin_cancel(Some(&Default::default()), None, "p")
            .await
            .unwrap();
        tokio::time::timeout(Duration::from_secs(1), &mut cancelled)
            .await
            .unwrap();
        assert!(runtime.is_cancelled("p").await);
    }

    #[tokio::test]
    async fn only_the_stopping_hook_can_finish_before_external_cancellation() {
        let runtime = PlanRuntime::default();
        runtime
            .register_plan("p", Default::default())
            .await
            .unwrap();
        let owner = Arc::new(AtomicBool::new(true));
        let corrective = runtime.for_corrective_calls(&owner);
        let other = runtime.for_corrective_calls(&Arc::new(AtomicBool::new(true)));
        runtime.begin_cancel(None, Some(&owner), "p").await.unwrap();
        assert!(runtime.is_cancelled("p").await);
        assert!(other.is_cancelled("p").await);
        assert!(!corrective.is_cancelled("p").await);
        runtime
            .begin_cancel(Some(&Default::default()), None, "p")
            .await
            .unwrap();
        assert!(corrective.is_cancelled("p").await);
    }

    #[tokio::test]
    async fn closing_admission_and_registering_a_plan_are_atomic() {
        let runtime = PlanRuntime::default();
        let (closed, registered) = tokio::join!(
            runtime.close_admission(),
            runtime.register_plan("racing-plan", Default::default())
        );
        assert_ne!(closed.is_ok(), registered.is_ok());
        if registered.is_ok() {
            runtime.complete_plan("racing-plan").await;
            runtime.close_admission().await.unwrap();
        }
        assert!(
            runtime
                .register_plan("inactive-plan", Default::default())
                .await
                .is_err()
        );
        runtime.open_admission().await;
        runtime
            .register_plan("reactivated-plan", Default::default())
            .await
            .unwrap();
        assert!(runtime.close_admission().await.is_err());
    }

    #[tokio::test]
    async fn cancellation_requires_the_owner_or_an_administrator() {
        let runtime = PlanRuntime::default();
        let owner = SentinelIdentity {
            known: true,
            user_id: "owner".into(),
            roles: vec![],
        };
        let other = SentinelIdentity {
            known: true,
            user_id: "other".into(),
            roles: vec![],
        };
        let admin = SentinelIdentity {
            known: true,
            user_id: "admin".into(),
            roles: vec!["admin".into()],
        };
        let anonymous = SentinelIdentity::default();
        runtime.register_plan("task", owner.clone()).await.unwrap();
        runtime
            .register_plan("guest", anonymous.clone())
            .await
            .unwrap();
        runtime.register_plan("other", other.clone()).await.unwrap();
        for caller in [&anonymous, &other] {
            assert_eq!(
                runtime
                    .cancel_plan_control(caller, "task", 0)
                    .await
                    .unwrap_err()
                    .code(),
                tonic::Code::PermissionDenied
            );
            assert_eq!(
                runtime
                    .cancel_all_plans(caller, 0)
                    .await
                    .unwrap_err()
                    .code(),
                tonic::Code::PermissionDenied
            );
        }
        let call = status_call(r#"{"plan_id":"task","wait_ms":1}"#);
        assert!(!runtime.cancel_plan_builtin(&call, "other").await.success);
        assert!(!runtime.is_cancelled("task").await);
        assert!(!runtime.is_cancelled("guest").await);
        assert!(runtime.cancel_plan_builtin(&call, "task").await.success);
        assert!(runtime.is_cancelled("task").await);
        assert_eq!(runtime.cancel_all_plans(&admin, 0).await.unwrap().0, 3);
        assert!(runtime.is_cancelled("other").await);
        assert!(
            runtime
                .cancel_plan_control(&owner, "missing", 0)
                .await
                .unwrap()
                .0
        );
    }

    #[tokio::test]
    async fn anonymous_control_can_cancel_anonymous_plans() {
        let runtime = PlanRuntime::default();
        let caller = SentinelIdentity::default();
        runtime.register_plan("task", caller.clone()).await.unwrap();
        assert_eq!(runtime.cancel_all_plans(&caller, 0).await.unwrap().0, 1);
        assert!(runtime.is_cancelled("task").await);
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
        runtime
            .register_plan("p", Default::default())
            .await
            .unwrap();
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
                    ..Default::default()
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
                    ..Default::default()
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
        runtime
            .register_plan("p1", Default::default())
            .await
            .unwrap();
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
                    ..Default::default()
                }],
                auth_session_token: String::new(),
            })
            .await;
        runtime
            .register_plan("p2", Default::default())
            .await
            .unwrap();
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
